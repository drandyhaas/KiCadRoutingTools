# awx -- topological routing of a BGA-to-BGA bus (#622)

awx routes the buses off a BGA -- an SoC to its DDR3, to a connector, to a
PHY -- each as one problem: where each net escapes each part, where each lane
crosses the others, and where each changes layer.

**To route a board's buses, read [Bus Routing](../docs/bus-routing.md):** what the
step does for you, how to run it, what to do with its result. This page is how it
works inside, for whoever works on it. It holds:

| | how it works | status |
|---|---|---|
| **The group's ends**<br>`group_ends.py`, `lattice_*.py`, `one_*.py` | One search lays everything the parts of a group of buses need -- every lane's two ends, every other ball's and pin's way out -- on the parts' own lattices. | **The bus step's first half.** |
| **The whole route**<br>`route_bus.py`, `whole_route.py`, `whole_*.py` | Plans every lane's **whole path before anything is routed** -- crossings, layer changes, geometry on the router's grid -- checks the plan against the router's own rules, and routes every lane in its band at once. | **Its second half.** |
| The braid's pieces<br>`braid.py`, `connect.py`, `corridor.py` | A bench's reading, and the routers that lay one lane or one pair in its band. | From the earlier router. The whole route reuses its router and audits. |

Two rules both keep:

- **It is general.** No net, face, board or part name anywhere in the code;
  every rule is geometric.
- **It is an autorouter.** The human's boards are tests, never seeds.

**Contents**

1. [The whole route](#the-whole-route) -- [results](#results), [running it](#running-it), [the bus step](#the-bus-step-on-a-real-board), [the group's ends](#the-groups-ends-group_endspy), [a row part's lattice](#a-row-parts-lattice-qfn_latticepy-opt-in), [how it works](#how-it-works), [the same answer on each machine](#each-machine-the-same-answer); its two solvers explained: [CP-SAT and HiGHS in the whole route](https://drandyhaas.github.io/KiCadRoutingTools/solvers/)
2. [The braid's pieces](#the-braids-pieces)
3. [Shared pieces](#shared-pieces) -- vias in pads, `rules.py`, measuring honestly, the tools, what came into `py_router` with it
4. [TODO](#todo)

<details>
<summary><b>Words this README uses</b></summary>

| | |
|---|---|
| **bench** | the board one bus is routed on: its field in the bus's own frame, everything else an obstacle |
| **ladder, K** | a bus's nets in the order its group gives them, in whole rivers (`coherent_nets.py`); K is how many of them a run takes, all of them unless `--k` says |
| **tooth / berth** | a net's escape at the source array / at the destination array: the end of the fanout's stub, where the lane starts / ends |
| **lane, single, pair, legs** | a net's routed copper between its tooth and berth; a single-ended net; a differential pair, one lane of two legs (P and N) |
| **dive, layer change** | a via along a lane; a pair's dive is two barrels |
| **tie via** | a ball's via to a pad of its own net straight under it on the other layer |
| **bar** | the least centre-to-centre distance two neighbouring lanes may have (0.232 mm here) |
| **island** | a piece of static copper -- a part's pads -- that a lane must pass on one side |
| **the human** | the original board's hand-routed copper on the same nets: a benchmark to approach, not a pose to match |
| **v** | vias, in the tables |
| **open, DRC** | nets not connected; DRC violations at the routed 0.1 mm floor |

</details>

---

## The whole route

The whole route decides every lane's whole path first, checks it against the
router's own rules, and only then routes it.

### Results

**Seven boards**, their inputs in `tests/fixtures/bus_boards` as the chain hands
them to the step (planes poured, no bus copper), each routed in one call at its
chain's sizes, the buses found by the step itself:

```bash
python3 tests/stress/bus_boards.py --out DIR [--cases h3,h616] [-j 2]     # from the repo root; 40 minutes for all with -j 1
```

| board | copper layers | buses | bus nets | vias | copper | bus nets open | violations | pads walled in | time |
|---|---|---|---|---|---|---|---|---|---|
| h3 | 2 | 1 | 53 | 82 | 1262 mm | 0 | 0 | 0 | 3 min |
| h616 | 4 | 1 | 45 | 50 | 856 mm | 0 | 0 | 0 | 2 min |
| orangecrab | 6 | 1 | 50 | 93 | 788 mm | 0 | 0 | 0 | 5 min |
| kintex | 8 | 4 | 74 | 78 | 1846 mm | 0 | 0 | 0 | 3 min |
| zynq | 4 | 5 | 135 | 240 | 3596 mm | 0 | 0 | 0 | 12 min |
| sdi | 8 | 4 | 119 | 214 | 4590 mm | 0 | 0 | 0 | 12 min |
| zynq7020 | 8 | 7 | 230 | 329 | 2766 mm | 0 | 0 | 0 | 5 min |

Every bus net is connected on every board, with no violation the step made and
no pad walled in. What a lay leaves open or walls in is joined at once, the lanes
in its way a track aside: five nets on `orangecrab`, six on `zynq`, one or two on
`h3` and `sdi`. Only `h3` is laid twice for it. The vias and the copper are all
that these nets have on the board handed on. The times are a Mac mini's, with
one job beside it. Told to keep to 4 GB (`KICAD_MEMORY_GB=4`) the step's processes
together held no more than 4.4 on any of 46 boards. A via or a millimetre more or less is a search's choice
among plans alike, and Linux can keep another of them than a Mac. Beside the
table: the designer of `h3` laid the same 53 nets with 92 vias and 1391 mm
(`fb_t2q_human.kicad_pcb`). The boards the step is judged on beside these are
the stress corpus's: see [measured](#the-ends-on-the-lattice-in-one-search),
below.

**Generated buses with known answers.** Two sets of buses made by
`synth_bus.py`, each routed by the bus step as any board is and graded on the
board it hands on:

- **`synth_handoff.py`**: 117 buses -- lanes that go round the destination on
  either side, parts at its corner and in the lanes' way (passives and rows of
  them, pin headers, mounting holes, rows of via barrels), the bus arriving at
  an angle, lanes crossing, pairs; a part in front of a tooth or a berth at
  every distance from none to past its reach, turned, on either layer; and
  walls of parts no lane threads, in front of the teeth and the berths and
  across the channel. All 117 are whole and clean; 113 of them do send lanes
  round the destination, the other 4 reach it without.
- **`synth_layers.py`**: buses on two to six routing layers, each beside its
  optimum on that many layers (`synth_bus.truth_layers`): reversed, blocked,
  interleaved, riffled and shuffled orders with the arrays' interiors closed,
  short channels, open interiors, walls, rings, pairs, and lanes ending on the
  destination's far face (`truth_wind`). On three, four and six layers, 75
  runs: all whole and clean, and the 39 whose optimum is known use exactly its
  vias.

### Running it

On a board, everything by default -- the buses found, their ends, their lanes
([the bus step](#the-bus-step-on-a-real-board), next):

```bash
cd awx
python3 route_bus.py BOARD.kicad_pcb --find                    # the buses it would route, and the parts it leaves
python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb             # ... routed
```

One bus of a board, at sizes of its own:

```bash
python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb --bus U1:U2 \
    --clearance-ceiling 0.1 --track-width 0.1 --fanout-track-width 0.1 --via-size 0.45 --via-drill 0.2
```

It exits 0 whenever it writes OUT, and says of each group of buses what stands on
the board (`the group's ends left 0 open, drc 0, 0 walled on the board`).
`--keep-work` keeps everything a run wrote under `OUT.bus/`.

The generated buses, side by side on this machine, each case drawn; `--sheet`
every case on one image a layer count:

```bash
python3 synth_handoff.py --jobs 4 [--only TAG,..] [--outdir DIR]
python3 synth_layers.py --layers 3,4,6 --sheet [--only TAG,..] [--outdir DIR]     # 2: the two-layer reference
python3 synth_ab.py OUT_A OUT_B                                                    # two runs of them, case by case
```

A bus's recorded run again in pieces, nothing before the piece run -- on a run
kept with `--keep-work`, WORK its `solo/DEST/bus.bus` (or `neg/DEST/bus.bus`)
under `OUT.bus/SRC-DEST.bus/`, SIZES the run's own:

```bash
SIZES=0.1,0.127,0.1,0.25,0.15                                       # clearance, track, escapes' track, via, drill
python3 replay_stage.py WORK WORK/run/r1 --sizes $SIZES --dest DEST whole_solve.py OUT.json   # one stage, as the run ran it
python3 replay_loop.py WORK WORK/run/r1 --sizes $SIZES --dest DEST OUT.json OUTDIR            # its loop from a given plan
python3 replay_round.py WORK OUTDIR --sizes $SIZES --dest DEST --k K --ends-from WORK/run/r1  # the whole route on its recorded ends
BENCH=WORK/run/r1/fo.kicad_pcb NETS=$(paste -sd, WORK/run/r1/nets.lines) DEST=DEST \
    python3 whole_render.py OUTDIR/loop/plan.json OUT.png                                     # look at a plan
```

The loop exits 0 with `plan.json` the snapped plan that passed, 1 when no
round got there, 3 when it stopped not converging, and 4 when it stopped at
crowded ends. A lane the router reports routed is not proof its net connects:
the step checks both ways (`check_connected.py`, `check_drc.py`), and so
should whoever lays a plan by hand.

`modal run awx/modal_whole.py::stage` replays one command in the cloud on the
laptop's files at their own paths.

### The bus step on a real board

`route_bus.py` is the bus step of the production chains: the
`/plan-pcb-routing` skill's Step 1a, the GUI's Bus tab, and
`py_router/autoroute.py`'s step 2a, with `--bus-step` from the start, else in
the second chain it runs where the first leaves a net open; each runs it as the
skill does. It takes a board
as the chain hands it on, finds its buses, and writes the board back with
them laid, in the board's own frame:

- a bus is every net between its source array and its destination that the
  ladder admits, and their copper, if any, is stripped. A pair through a
  termination part between the arrays -- a two-pad part with a pad on each
  leg -- is laid as every other termination is (`waypoint_pairs`, then
  `pulled_nets` below): the part's pads off the pair's nets for the step,
  each leg's stub to it left to the rest of the chain. Refused, a memory
  bus's clock pair was left to the chain whole. Refused and named, for the
  rest of the chain: a pair leg whose partner is refused or is no lane
  between the arrays (a leg pulled to another rail by a part of its own) --
  a pair is laid whole or not at all. The whole route names a net by its
  name's last path part where no other net's name ends in it, else by its
  full name (`ENABLE` and `TEST/ENABLE` are two lanes):
  `coherent_nets.net_keys`, and every pattern the step hands a checker or
  the fanout engine selects that net alone;
- its ends -- each net's tooth at the source and berth at the destination --
  are its group's: one model chooses them for every bus off the source,
  together with the arrays' fanout, and lays them on the board, the **shared
  field** ([each source's buses, one group](#each-sources-buses-one-group),
  below);
- the board is turned into the flow frame (`flow_frame.turn_for_ends`): the
  quarter turn that points the centroid of the bus's balls at that of its
  far pads along +x, unless it leaves the two parts' own pad boxes more
  beside each other than ahead -- the bus's balls off to one side of a large
  source -- when the boxes' turn is taken, the frame the ends are planned in
  (a bench turned by the balls alone was refused there, and the bus laid
  nothing);
- the whole route runs on the ladder's nets (`--k K` for its first K). A
  pair's two legs stand in one river of the ladder, side by side, so no
  checkpoint runs a leg alone as a single (the zynq LVDS bus had RX_D3_N in
  its second river and RX_D3_P in its fourth); and a K that falls between
  two legs leaves the first out with its partner, so the run is a net short
  of K rather than a pair run as one leg (`coherent_nets.whole_pairs`);
- the routed board is turned back.

It is graded where it is written:
- every bus net connected;
- no DRC violation on a bus net;
- the whole board no worse than it came.

The rows of the board's `.kicad_dru` length and skew rules are named (the log,
the BUS line's `length rows`, the summary's `length_rows`) and not counted:
the bus is laid untuned, and an unrouted net is never measured, so the board
as it came would always read cleaner than any bus. Tuning the lanes to those
rules is #1363.

It hands on what it laid connected, never nothing for the sake of a few nets:
a net the whole route left open, and a bus net the grade finds open on the
board or named in a violation of the bus's (or of the board's, when the board
came out worse), goes back as it came -- its own copper, if it had any -- and
the rest are graded again. Another net's copper the step laid -- the arrays'
other nets, fanned out with the bus on the shared field -- in such a
violation goes back first (`changed_nets`; never a plane's net, whose drops
the step lays by the dozen), as the bus is what the step is for (summary
`others_put_back`). The nets put back are named in the summary's `refused`,
for the rest of the chain to route. The bus is handed on whenever its own
nets come out connected and clean; a violation the board still has more of
than it came with, on no bus net, is named (`board_violations_added`), never
a reason to throw the bus away: sdi_mipi_conv's SDI bus on four layers, 14
nets laid clean, had been refused whole for one cap pad on a via the arrays'
fanout had laid under it.

The differential pairs **no bus has go first** (`served_pairs.led_first`).
Before the step lays its first bus, `bga_fanout.py --diff-pairs` leads each
pair that the pair step will lay out of the arrays the buses serve, its two
legs side by side to the array's edge, as the chain does on a board without a
bus. The buses' fan-out and lanes then stand round those ways; the balls of the
supplies are left to the step, which plans them with its lanes. Led out after
the buses, such a pair found other nets' vias on its way, and left at another
face with its legs on the wrong sides, or on an inner layer. The pair step
goes on from where they end. At an array the buses then lay nothing on, the
ways out are taken back, and the chain fans it out.

Last, the pairs that did not get out so -- a ball dropped, the legs apart, or
on the wrong sides for the pads they go to -- get their **teeth**
(`served_pairs.lay_teeth`), on the board every group, router round and supply tie
has finished. A pair no bus routes, both of whose legs are balls of an array the
step served and
that the pair step would not lay single-ended as short, leaves its array as a
pair: from the field's two dog-bones (a via tooth, the vias kept) or from its
two balls on their own layer (a ball tooth, its escape taken up), each leg a
run, a 45-degree jog and a run, the leg behind stepping round the front one's
via or ball, the two at the pair step's spacing past the array's last row with
the pair step's own setback clear ahead. Every face on the pair's half of the
array, both kinds, every layer and both hands are options, each graded at
check_drc's pairwise clearance; one that needs another tooth pair's escape
gone holds that pair to a ball tooth (an inner pair's way out below is often
the column its outer neighbour leaves free by not using vias, as a human lays
a SerDes corner), and one small CP-SAT model chooses: the most teeth, then the
fewest vias, a layer no pour covers, the shortest. Legs on the wrong sides for
their far pads count as the four vias it takes to cross them: a pair laid side by
side keeps P on the same side of N however it turns, so which side is right
follows from the way out, the way to the far pads and how those stand
(`hands_agree`). A pair
whose far end has surface pads on both outer faces (card-edge fingers) is left
to the chain's finger rules. A pair with no tooth keeps the field's escapes and
is named in the step's summary (`pair_teeth_left`) with what refused it first,
so each miss says which kind of option would have fitted; the chain's re-fan
(`autoroute.refan_served_pairs`) takes up only those, and the pair step goes on
from every tooth (`autoroute.bus_handoff` reads `pair_teeth`). Over the eleven
bus boards' chains the coupled pairs rose on three boards (20 to 23, 7 to 8,
17 to 27 -- that board's eight SerDes pairs 3 to 7) and fell on none, with no
net left open that the step without teeth joined, every board inside the hour.

A board with inner copper layers is taken as it is. The lanes run on every
copper layer, the planes' included (`route_bus.all_layers`: F.Cu and B.Cu
first, as `ROUTE_LAYERS`, which names them instead where it is set), and
every via is a through via. A layer that carries a pour is crossed by the
lanes: each poured net is graded on the board as it came and as routed, each
refilled, and a split the bus made is named (`plane_grade`, the BUS line's
`planes=`). The nets handed on are protected in the board's project (#521),
with those it came with protected -- an earlier group's among them -- and
their lanes are **locked**: KiCad's `(locked yes)` on every track and via the
step hands on (`route_bus.lock_lanes`). A later step lifts a project's
protection by naming the net exactly; nothing lifts a lock (#1261), so the
rest of the chain routes round the lanes and connects to them, never strips
them. On sdi_mipi_conv the route step after the bus step, given the same bus
board unlocked, ripped DDR3_A2 -- a lane the step had connected -- and left
it open.

**The buses** are the step's own choice (`route_bus.bus_plan`, at the
chain's sizes). A bus is the nets between a ball array (`is_array`: balls
past the outer two rings, on two nets or more -- a QFN's interior is its
exposed pad, and the pad's openings for solder paste, drawn as pads with no
copper and no net, are no balls, nor are pads half as long again as wide: pins,
which a chip turned by 45 degrees has on a slanted grid) and another part, the
nets the ladder admits (`find_buses`):

- to **another ball array**, `MIN_BUS_NETS` (8) nets or more -- the larger
  array the source;
- to a **row part no track passes between the pads of** at the chain's sizes
  (`row_gap`: the gap between two neighbouring pads along its rows less than
  a track and a clearance either side), so its lanes must arrive in its
  pins' order. Each is a bus of its own, the largest first: off one face of
  the source (`side_of`) those of `MIN_GROUP_NETS` (4) nets or more when one
  of them has 8 or more. (Joined into one bus with one outline round all its
  parts, no lane could pass between two of them to a third: on a board with
  four rows of series resistors round its FPGA, 160 pairs of lanes out of
  order that the search of the ends had in order.) A row part whose rows
  stand on both outer faces (an edge connector's fingers, `two_sided`) is one
  when the bus arrives at one face alone (`bus_face`): that face's fingers are
  its row, the other face's other copper;
- to a **row of small parts** (`small_rows`): 8 or more series parts -- two
  surface pads each, a coupling capacitor, a series resistor -- each with one
  pad on a net whose only other pad is a ball of the array, those pads on one
  line on one outer layer and every part's other pad on the same side of it. It
  is a bus as a row part is, its middle part first (a bus's first part is its
  frame's). A series part
  on the way to another ball array is none: it is a lane of that array's bus.

Every other pair of parts is the router's, named with why: two arrays
sharing fewer than 8 nets; a part that is neither a ball array nor a row
part; an edge connector the bus arrives at on both faces, which the row model
does not take; a row part a
track passes between the pads of; a row part off a face where none has 8
nets, or with fewer than 4 beside one that has; a row part or a row of small
parts whose pads stand less than `NEAR_PART` (3 mm) from their balls: no lane
fits between the two. A net on both parts that
the ladder does not admit (another part on it, more than one pad on a part)
is the router's too (`find_buses`' `left`).

**Each source's buses are one group**, their ends chosen in one model
([below](#each-sources-buses-one-group)): its array buses first -- a memory
bus first of those (`memory_bus`: half its nets or more read as a DRAM byte
lane or command and address group, `length_matching.classify_ddr_nets`),
then the larger -- then those from chip to chip
([below](#lines-that-go-on-from-chip-to-chip)), then its row buses, the
larger first. The groups go
largest bus first, each on the board the one before handed on, and no array
is two groups': a bus that would share an array with an earlier group is
left, named.

`--find` prints the plan -- the buses in order and the parts not taken, each
with why -- then whether the full-route ways run the step
(`routing_defaults.BUS_STEP`, off, or `--bus-step` where the user has asked for
it), then the `--bus` line that names them, and stops.
`--bus SRC:DEST`, repeated, names the buses and their order instead (DEST a
part, or several, `U4+U3`: a group bus); the buses it names off one source
are one group too, and with them one between two parts that they end at
(`U1:U2`, `U1:U3` and `U2:U3`, `bus_groups`). Any other bus that shares an
array with another source's is a usage error. `--src SRC --dest DEST` names
one bus, as `--bus SRC:DEST` does.

Every stage runs under the chain's own policy (`step_policy`), the step's own
imports of the chain's modules included: a module reads its policy when it is
first imported, and the in-process stages run on the modules the step
imported (`tests/test_622_route_bus_policy.py`).

It routes at the chain's sizes, given as the routing CLIs take them
(`--clearance`, `--track-width`, `--via-size`, `--via-drill`, ... and
`--fanout-track-width` for the escapes). One omitted is resolved as
`route.py` resolves its own: see
[One source for every routing number](#one-source-for-every-routing-number-rulespy).
A via in an array's ball is sized to the pad by the production fanout, as in
the chain's own fanouts.

**The arrays' fanout is the group's.** The search of the group's ends
([below](#the-ends-on-the-lattice-in-one-search)) lays every ball of the shared
source and of each destination that is a ball array -- the buses' balls, every
other net's and every plane ball -- together with the lanes, so the step needs
no fan-out before it. A ball of a poured net goes down to its plane by a via
beside it or in it, may share one with its neighbours of the net, or straps to
one that has a way down; where the rung's via fits nowhere it takes the largest
of the fab ladder's that does.

**A bus net's own copper comes off first**: an escape an earlier step or a hand
laid it would stand in the field's way (`make_bench.strip_unlocked`). What the
board locks stays, and the lanes are laid with it
(`tests/test_622_old_escapes_off.py`).

No escape's via stands on **another net's drawn copper**, on any layer -- a
rail's fill drawn on the far side of the board beneath the array
(`check_drc.FilledCopperGate`).

**A tie via's site is its net's via from the start.** A destination ball with a
pad of its own net under it on the other layer -- a terminating resistor on the
back, under a DDR clock pair's balls -- is tied by a via at the ball
(`fanout_from_plan.tie_vias_under`); its site stands on the board the search
reads as a via of its net, so no other net's lane runs or stands on it.

No part is moved for the field: every track and via is measured round the
passives where they stand. The board's DRC then measures the field. (The lanes
may move one of the small parts by an array, 0.9 mm at most:
[crowded ends](#crowded-ends-ends_findingspy-ends_nudgepy-ends_reescapepy).)

`zynq_ad9364` (`boards/`: its source, license and changes in
`boards/NOTICE.md`), its planes poured as the stress run poured them, and its
buses at the stress run's sizes -- its fanouts' 0.12 mm track at 0.09 mm, its
routes' 0.15 mm track and 0.45/0.3 mm vias:

```bash
cd awx
mkdir -p tmp/zynq/src/boards_set1
gunzip -c boards/zynq_ad9364.kicad_pcb.gz > tmp/zynq/src/boards_set1/zynq_ad9364.kicad_pcb
cp boards/zynq_ad9364.kicad_pro tmp/zynq/src/boards_set1/
STRESS_DIR=tmp/zynq/src /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
    ../tests/stress/strip_routing.py zynq_ad9364
python3 ../py_router/route_planes.py tmp/zynq/src/boards_unrouted_set1/zynq_ad9364.kicad_pcb tmp/zynq/planes.kicad_pcb \
    --nets GND RFGND VCC_1V8 --plane-layers In1.Cu In1.Cu In2.Cu --layers F.Cu In1.Cu In2.Cu B.Cu \
    --clearance-ceiling 0.2 --hole-to-hole-clearance 0.25 --via-size 0.45 --via-drill 0.3 \
    --power-nets GND RFGND VCC_1V8 --power-nets-widths 0.4 0.4 0.4
SZ="--clearance-ceiling 0.09 --track-width 0.15 --fanout-track-width 0.12 --via-size 0.45 --via-drill 0.3"
python3 route_bus.py tmp/zynq/planes.kicad_pcb --find $SZ                          # the buses, and the parts left
python3 route_bus.py tmp/zynq/planes.kicad_pcb tmp/zynq/bus.kicad_pcb --inproc $SZ
```

The zynq's **six-rail board** is the same unrouted board with In2 split six
ways -- VCC_3V3, VCC_1V8, VCC_1V5, VDD_DIG, VDDA_RX_LO and VCC_1V0 -- beside
In1's GND and RFGND:

```bash
python3 ../py_router/route_planes.py tmp/zynq/src/boards_unrouted_set1/zynq_ad9364.kicad_pcb tmp/zynq/zr6.kicad_pcb \
    --nets GND RFGND VCC_3V3 VCC_1V8 VCC_1V5 VDD_DIG VDDA_RX_LO VCC_1V0 \
    --plane-layers In1.Cu In1.Cu In2.Cu In2.Cu In2.Cu In2.Cu In2.Cu In2.Cu --layers F.Cu In1.Cu In2.Cu B.Cu \
    --clearance-ceiling 0.2 --hole-to-hole-clearance 0.25 --via-size 0.45 --via-drill 0.3 \
    --power-nets GND RFGND VCC_3V3 VCC_1V8 VCC_1V5 VDD_DIG VDDA_RX_LO VCC_1V0 \
    --power-nets-widths 0.4 0.4 0.4 0.4 0.4 0.4 0.4 0.4
```

Each bus's process ends its own log (in its group's directory under
`OUT.bus/`: `solo/DEST/bus.log`, or `neg/DEST/bus.log` in a group of
several) with its grade:

```
BUS U1->U2 K=.. round=.. lanes=../.. vias=.. copper=..mm connected=0|1 drc=N secs=.. | on the board: ... secs=..
```

and the step's own log grades the board each group hands on (`board_grade`:
the group's ends left N open, its DRC, N walled on the board).

Walled are the arrays' other balls the step walled in (#1348): reachable
on the board as it came, and from nowhere once the locked lanes are laid, at
the finest a later step draws (`_cage_rung`: the fab ladder's last via and
clearance, and the track route.py's last retry ends at, the fab floor of the
board's layer count) -- each one's net ships open. The walls are the
copper no later step moves: the bus's, the nets an earlier step protected, a
pour's, locked copper and the pads. Another net's escape is no wall, as the
route step takes it up and lays it again -- save a via on an array's sites,
which walls the array's balls whatever its net: under an array each ball's
way out is its own via's, through the sites the field leaves empty, and the
route step moves no other ball's via. Read as copper a later route takes up,
the eight drops and escapes round one ball's via passed a field whose route
step found no way for that ball's net, and it shipped open
(`tests/test_622_site_vias_wall_balls.py`; a poured net's ball is its
pour's). They are named in the log and in the summary's `walled`.

A pad that ALL the copper shuts in as it stands, the other nets' escapes
with the bus's, is walled too, named apart (`by_all`): route.py is asked for
its net first, and takes up what it may. The field asks the same of each ball
in its own view (`group_ends.shut_in`) and is laid again with a site beside
it left to its own net. A poured net's is named and left to its pour's steps.

A pad beside the arrays LEFT IN A POCKET is walled in too, named apart
(`pocket`; `route_bus._pocketed`). The cage test asks whether a pad reaches
the rest of its net, and any copper of its net it reaches counts: two
decoupling capacitors side by side in the field between a memory bus's
arrays, the lanes closing round the spot on every layer with no via site
left in it, each pad reached its neighbour of its net and read free -- a
poured net's pad asks that test alone, its pour's to join -- and the rail and
the ground shipped open at both. The pocket question is the cage test asked
with the net's other BARE pads in the view lifted: a pad no copper of its
net joins is a pad later routes must reach, not copper that reaches on. A
net whose other pads all stand bare in the view may close there, and is left
to the cage test (`tests/test_622_pocket_pads.py`).

A SUPPLY PAD'S WAY IS A VIA SITE, not the edge of its view (`no_way`;
`route_bus._ways_closed`). A pad of a poured net whose pour stands on none of
its layers -- a capacitor's rail pad, a connector's ground pin -- is joined to
its net by a via, and the cage test takes a way out to the edge of its view
for a way: a capacitor's pad under an array, the field's inner teeth across
its one free site, and a connector's ground pin, a lane's via just behind its
inner end and the lane's run over the pin on the other face, each passed
every test of the step and shipped open. Such a pad, no copper of its net
joining it, is asked for a via site its own layer reaches at the finest
a later step draws -- a point of the route step's tap grid where a via
fits on every layer -- or a via of its own net it reaches, within the cage's
view: in a small view round the pad first, the whole view only where that
finds none, so a few hundred pads take a few seconds. It is asked of the
pads beside the arrays. Where the field
leaves one no way it keeps a place for the pad's own via (the lattice,
below); after the lanes the lay's remedies count it walled (`walls_made`), so
a lane lifted and routed again that leaves such a pad no way is not kept;
and the grade names one still left so apart -- named, not counted, so no
rung lays the group again for it (`tests/test_622_supply_way_field.py`,
`tests/test_622_supply_way_lanes.py`).

The lay asks the same of its own lanes first (`route_lanes.lift_walls`): a
ball of the bus's parts the lay walled in has the laid lanes walling it
lifted and routed again, in their order, round its way out -- the via site
nearest along the way its layer reaches with their lanes gone and their
fanout standing (`route_bus.ball_way`), the way itself and the via reserved
-- kept where every one of them routes and the ball is reached, else the
next sites along its ways in turn (`WALL_SITES`, six at most), and all as it
was when none serves. The nearest site alone lay a clearance off the lifted
lane's own tooth, which stands, and left the lane no room to leave past it.
Asked with the walling nets' whole copper gone, the site lay under one lane's
own escape on an inner layer, which no lane routed again could clear;
reserved as a straight line from the ball, the way round the end of the
walling lane's own fanout run was left open, and the lane routed again took
that end and walled the ball once more.

A pad left in a pocket (walls_made asks the pads beside the arrays the
grade's pocket question) has THE VIA PLACES IT HAD BEFORE THE LANES tried
first, nearest first: each with the laid singles standing on it or on the
way to it lifted and routed again round it; then the ways above. The lane
whose copper taken away freed a capacitor's ground pad left it a via site
six millimetres off, past four more lanes, round which none was routed
again; the site it had stood a fifth of a millimetre from the pad, under one
lane on each of two layers. And the rail pad beside it, freed by a lane
routed again round a site five millimetres off, had that lane run on past a
resistor pair's pads, whose net the chain then shipped open. A remedy kept
holds its way and site reserved while the next is routed: a lane routed
again for the ground pad took the site it had just been routed round for the
rail pad beside it, and walled that pad in once more.

Where a lane's band has no room round the way it is routed again in no band,
and there it keeps off what every OTHER BUS of the group has planned, laid or
not and whatever the standing order (`joint_lanes.foreign`'s `every`), as it
does off its own bus's lanes not laid yet: they planned round it where it
lay. One lane of the first bus, moved so for a capacitor's pad onto an inner
layer, lay there across eleven of another bus's sixteen, and all eleven were
left to the group's router; kept off them, another via site of that pad
serves. Where none does, those no lane found a way round are asked again
without the other buses' plans, last of all: a pad shut in for good weighs
more than lanes still to be laid (`tests/test_622_supply_way_lanes.py`).
The few lanes a bus's lay leaves open, planned again by themselves
(`whole_route.mini_reroute`), are held to the same: first round what the
buses after it have planned (`JOINT_EVERY`), and without it only where that
lays no more of them. Two lanes planned again across the next bus's plans
cost it three of its ten.

A ball that leaves walled in all the same has its WHOLE way out kept,
BETWEEN the lanes (`route_bus.ball_channel`): the cage test's own way from
the end of the ball's copper to the rest of its net or the edge of its view,
never across a lane, through the least room that has to be made. The laid
singles a track along it is short of its clearance to are lifted, the way
reserved, and they are routed again round it -- each in its band, else in
its band a lane's slice wider (`braid.route_lane`'s `slack`), so a lane
parts from the way and keeps its place in the bundle; a lane with no room to
part stands, and the way is asked for again clear of it. A ball of an
array's second row, its stub out between two lanes that ran on side by side
a track's width short of a track's room, had kept nothing by its via site:
the wall stood past it (`tests/test_622_ball_channel.py`).

**The plan is asked first** (`kept_ways.py`, the loop's `keep_ways`), on two
routing layers and one bus. The plan that passes is read as copper on its
bench -- a single's pieces a track wide, a pair one track over both its legs
-- and given the same cage test. For a ball it walls in, the way out between
its lanes is laid on a copy of the bench as a track of the ball's own net, a
track and a cell of the cage test's raster either side wide, and the loop is
run again on that bench from the round's solve, with its flips, cuts and
history: the geometry moves every lane off the way together, which the lay,
a lane at a time and each in its band, cannot. The plan that passes there
stands; the lay routes round the way as round any copper and takes it up
from the board it leaves, every piece or the run stops. Where no plan passes
with the way kept, or a ball has no way, the round's own plan stands and the
lay's guard is left to it, said in the round's log. A lane's two ends, which
no plan moves, stand in the way's question as walls of the lanes' own bar
to static copper: asked for through the least room that has to be made, the
lanes soft, a way had passed one lane's end 0.03 mm inside that bar with a
tenth to spare on its other side -- a finding no round mends, and the loop
stopped with the ball walled in. A ball whose way out ran
between a lane and a fixed pad a tenth of a millimetre short of a track's
room shipped walled in: the lay routed the lane again to the bare clearance
of the way, a raster cell short of what the cage test asks, and the lane
beside it left it a hundredth too little to give more. Not on a solve's
relayed bench (more routing layers than two) nor among negotiated buses:
there the lay's guard stands alone (`tests/test_622_kept_ways.py`).

**A plane ball the lanes cut off its pour with no way back is walled**, by
the grade and by the remedies alike: its piece of pour (`_pour_pieces`: the
net's pour read on the raster as the filler leaves it -- inside its zones,
its minimum width and clearance clear of other copper -- joined through its
own vias, the pieces on the view's edge the main one) is off the main one, and
no track of the finest size a later step draws joins the two on any layer
(`_pieces_with_way`, the cage question asked of the piece). A piece the route
step can join on another layer is its to join, and no wall. The grade counts
such a ball of `plane_balls_grade`'s `cut` walled (`pour_cut_walled`); the
lay's remedy (`lift_walls`, once a piece) keeps its piece a way back to the
main pour on the poured layer, a strip of the fill's width, across the fewest
lanes -- each crossing dear (`pour_channel`) -- and routes the lanes it crosses
or is short of room to again round it, off the poured layer there or round.
**A remedy then asks the grid's balls a second time**: it selects on the
raster, and a ball the route grid alone walls in -- a way through an exact fit
no grid point lies in -- is asked again, its way asked as the grid asks it: to
the rest of its net, no exit by the view's edge, a grid's screen margin to
spare (`ball_channel`'s `far` and `spare`). So is a ball left as laid because
its way out to its view's edge asked no lane to move: past that edge the way
comes to nothing. The plan keeps such a way only
inside the cage's view (`kept_ways`); a farther one, and a pour's, is the
lay's (`tests/test_622_pour_cut_walled.py`).

It exits 0 whenever it writes OUT (#1738): the bus nets it hands on connected
and clean (those it put back are in `refused`), or none handed on and OUT the
board as it came. The summary's `exit` says which, and over several buses it
is the worst bus's status (`max`): 0 every bus routed; 1 one or more came
through as they came, while OUT may still carry the others routed; 2 the
step's own check refused a bus (the turn back failed, the pull pads were not
found again) and handed it on as it came. Each bus's own status is
`buses[].exit`, and the summary's `plan` holds the buses taken and not, and
why. A non-zero process exit means no OUT was written: 2 for a usage error
or a `--src`/`--dest` bus whose turn into the flow frame failed, any other
code otherwise. A bus net it does not hand on goes back as it came: its
earlier copper, where that copper still clears what the step laid.

The rest of the chain on the board the step hands on is
`awx/chain_after_bus.py PRE_BUS BUS OUT [--sizes CLR,TRK,VIA,DRILL] [--grade
GRADE.json]`: autoroute's chain from its bus step on (the step itself and the
planes read off the two boards, not run again), with the settings the bus
development routes under -- the later route passes' leave to rip and their
search budget (`awx_settings.CHAIN_ENV`; `autoroute.py --bus-step` gives the steps after a
kept bus step the same settings, so its own run is this chain). Its sizes are
read off PRE_BUS, as `autoroute.py --bus-step` reads them off its input: BUS's
project has its minimums lowered to the smallest via the step drew, for its
copper's grade (`tests/test_622_chain_sizes_before_bus.py`). `--grade` grades OUT board-wide: open nets,
`check_drc`, and KiCad's own DRC after a refill -- the violations PRE_BUS
already carries (a pad the placement put inside the board's edge rule) counted
apart (`kc_preexisting`, `kc_copper_preexisting`) and left out of `kc_copper`,
as the corpus grader subtracts its input board's
(`tests/test_622_chain_grade_preexisting.py`).

#### Row parts, pulls and group buses

**A bus to a row part.** A bus's destination may be a row part -- a QFN, a
connector, its pads in rows round its edge (`escape_moves.row_part`): the
plan's where no track passes between its pads, or any `--bus` names. Its
ends are laid on a lattice of its own ([below](#a-row-parts-lattice-qfn_latticepy-opt-in)):
straight out of the pin, or by a via beside, before or behind it, and out
under the row on another layer between the vias of its poured pins, which
keep theirs (`tests/test_622_row_lines_under.py`).

**A row of small parts** (`route_bus.small_rows`, `part_rows.py`) is a row
part's pins made of several parts, each a row of one pad. On a board with an
x8 card edge its eight receive pairs went to the fingers' face and its eight
transmit pairs to their coupling caps on the back: taken together off
the array's face, all sixteen pairs were routed coupled. The receive pairs
alone, taken as a bus with the transmit pairs left to the chain, ran along the
array's face past the transmit balls' escapes, and two transmit pairs were
routed single-ended.

A net that other pads alone keep out of the bus is laid as a lane of it
(`route_bus.pulled_nets`): one pad on each of the bus's two parts, and any
other pads -- a pull, a termination, a test point, another part's pin --
each a stub off the lane. A rail stays the router's: a net with a zone, or one
on more than `LEFT_PARTS` parts. So a pull-up or pull-down joins its bus, a
fly-by DDR3's address and command nets join theirs through the resistor arrays
that terminate them to Vtt past the memory, a clock pair through the resistor
across its legs, and a net with a test point on it. The stub pads come off
their nets for the step and go back on in OUT, for the chain to connect the
stub.

A net with a pad on the parts of several buses off one source -- an address
line to two memories -- is ONE lane from that source
(`route_bus.lane_owners`). Which bus's is decided for all that has to arrive
together: a byte with its strobe, the addresses with their clock
(`length_matching.classify_ddr_nets`), a pair, else the net by itself. It is
the bus whose ends of them all are nearest their source balls, a tie the
earlier bus of the group. Net by net a byte came apart, and some of its bits
arrived by way of the farther memory, 120 ps after their strobe. Every bus's
process reads the group's buses (`negotiated_buses.GROUP_BUSES`) and names
the same owner off the board. To the other buses off that source it is no bus
net, and its pad on their parts a stub off that lane, unless its line goes on
there ([below](#lines-that-go-on-from-chip-to-chip)). The group's field gives
that pad its way out as it gives every pad of
its parts, so it carries copper of the lane's net before any lane is laid:
the lanes' connectivity is read without the copper that stands on a pull pad
alone (`route_bus.lane_view`), as a row of that copper against its own pad is
no violation. The hop from that pad to the lane is the chain's, as every
stub's is.

A stub pad of a routed lane that a short tie reaches from its net's dog-bone
via at either array -- at most `ATTACH_PITCHES` (1.5) of the array's ball
pitch, straight or along the array's ball and gap lines round other copper;
from the ball itself where it has no via and the pad is on its layer -- is
joined to it by that tie on the routed board, on the pad's layer, as the
human ties the zynq's TX_FRAME_N into its pull RX10 under U1
(`attach_pulls`). The pad is then its lane's own copper and every other
net's obstacle, and the pull is connected when the lane is. A longer tie
would run across the ball lines the lanes need into the array, so the
zynq's FB_CLK_N and AD9361_RST pulls, beside U5, are left to the chain.

**A group bus: one source, several ends**, where `--bus` names one (the plan
makes each part a bus of its own). The zynq's USB bus (U1 to U4, 11
nets) and Ethernet bus (U1 to U3, 8 nets) overlap: their balls interleave on
U1's east face, and routed one after the other the second meets the first's
lanes across its way. A group bus, `U1:U4+U3`, routes them as ONE whole
route in one frame, its DEST naming both parts (`whole_frame.Group`). The
parts' copper boxes are joined into one outline -- the strips between them
closed into POCKETS, wider gaps left open as notches -- and walked round in
one order, each lane placed where it enters the outline. The lanes entering
on the FRONT, the walk under the hull's edges facing the source, end from
the trunk; the rest ride the rings round the hull. A berth in a pocket
leaves it by either of its mouths, or straight under the part in front of it
on a layer that part leaves open. Its ways out are ranked by their depth and
by the pins each mouth's leg passes -- a pad within a stub's length of the
leg, of ANY part of the group: a leg down a pocket runs along the row of the
part that is its other wall as it does its own part's. A way under a part
runs on a layer none of the part's own pads stands on, and no other part's
pad within a lane's reach of THAT WAY'S OWN LINE (decaps on the back layer
under a QFN close it there: `whole_frame.open_on_line`). Read off the part's
whole box instead, four caps on the front layer between a two-row
connector's rows, each at one place, closed that layer under all 19.6 mm of
it: the far row's lanes, which the hand-routed board runs over the near row
on that layer, were held off it, and one taken round the connector's end
left a net open. The solve's cuts under the part and the geometry's bound
read each lane's own way (`whole_frame.under_open`); the fixed copper
the 2-D geometry reads has a part's box as copper on its own pads' layers alone,
the other parts' pads in it standing as themselves (`whole_frame.own_layers`,
`whole_passages.fixed_copper`), with the bus's own stubs and vias under an opened
part kept as copper. Read as
closed on every layer by the geometry alone, the lanes planned under a PHY
were pushed out to its box's edge, into the 1.5 mm strip between it and a
connector, and three nets were left open. The lanes leaving one mouth land
on it in their order along the walk, a lane's room apart from the mouth's
end at their own part's wall (spread evenly over it where it is too short
for that): spread over a wide pocket's whole mouth, a part's lanes landed a
pocket's depth from it, and their legs cut back across the strip on the
berths' layer, through parts standing there that no solve sees -- five lanes
through a row of passives whose gaps take one lane each, two or three left
open in every round.

A pocket need not be a strip between two rows. Three chips at the corners
of a triangle close into ONE pocket with three mouths, one of them eleven
mm wide with a chip's whole face behind it, and three rules keep its lanes'
legs from crossing where no place on the walk shows it
(`Group._mouth_place`, `_open_stretch`, `landings`):

- the lanes of one mouth stand along it **in the order of their berths
  along the pocket's walls**, walked from the mouth's one end round to its
  other -- for a part at an end of the mouth that is its nearest pin first,
  as before; a part at NEITHER end (one the mouth looks at across the
  pocket) has its lanes where its wall's points stand nearest the mouth, in
  its wall's order. Ranked by their depth from the nearer end, a chip's
  west face stood at another chip's corner in the reverse of its pins'
  order, every leg across every other;
- a mouth is a way only where the straight leg to it goes **through no
  part** (one that does goes round that part's corner, past pins and across
  lanes nothing counts), unless no other way is left;
- a mouth's line is taken **less what of it runs along a part**: the
  outline's edge between two parts' corners leaves a face at a slant, a hair
  off it for millimetres, and a chip's north-face lanes landed at its
  south-east corner, their legs drawn straight through the chip.

A row lane's **tail**, from its landing down the row to its berth, goes
over the stub ends it passes: where its straight tail would come within a
lane's room of an earlier lane's stub, it goes by a point that room beyond
the stub's end for every lane between the two (`F.tail`). A stub standing
further out than its neighbour's lane runs was crossed by that lane on the
stubs' own layer. On that three-chip bus the first audit's same-layer
crossings, which the solve's own check counted as none, went from 15 to 2.

The lanes of a mouth's end land a lane's room apart **across their
tails**, not along the mouth: each after the first takes the mouth's length
that puts it that room from the tail before it -- no more than twice the
room, and the room itself where the mouth has no length for more. A lane's
room apart along a mouth 36 degrees off their way, three lanes of a chip's
far face left 0.19 mm apart, less than a track and its clearance. The
embedding parted them round a berth's via the wrong way, across that berth's
own lane, in the stretch past the route's end where no solve and no layer
cut has a say, and that net was left open (`tests/test_622_two_end.py`).

#### Lines that go on from chip to chip

A controller's lines to two memories have a ball on three arrays. With a bus
to either memory alone, such a line is a lane of one of the two, and its other
half is left to the router, net by net: the strobes came out uncoupled there,
one of them 82 mm long for bits of 8 to 28. A hand lays two buses in a row, to
the one memory and straight on from there to the other. So does the step.
Where `MIN_BUS_NETS` nets or more have one ball each on the same three arrays
or more (`route_bus.shared_lines`), the way from chip to chip is a bus of the
group as well (`chip_hops`: each chip joined to the nearest of those before
it), and each of these nets is a lane of that bus too (`line_buses`). The two
lanes of a line end at one ball.

- **The ends.** The group's one search has both lanes in its queue. Inside the
  chip where they meet they share the ball's stub and its via, counted once;
  from the chip's edge on they are two lanes like any two, leave it at two
  places and cross at a dive's price. A pair goes through on its two vias,
  coupled into the chip and out of it.
- **Where two of them cross.** The lanes of the one bus run along the very edge
  that those of the other go in at. Read from edge to edge the two only touch
  there, and ten of forty-five lanes from chip to chip went over one of the
  source's unseen. In such a group every lane is taken from a step inside its
  part, and two cross where they CHANGE SIDES (`lane_ways.over`,
  `one_buses.py`).
- **The lanes.** To every stage of the one bus the other bus's lane of the same
  line is a net of another name with no pad (`joint_lanes.foreign`): in the way
  of all of its lanes, and none of them. The field says whose each piece of the
  ends is (group.json's `whose`), and what both stand on is locked until the
  buses are merged, so that neither moves the other's via.
- **Its name.** A bus off the group's source is called by its destination, one
  from chip to chip by both its parts, `U2-U3` (`bus_name`): on the console, in
  the work folders and in the group's plan. Buses that share a line are routed
  again together, on a rung too.

`tests/test_622_lines_chip_to_chip.py`. Two boards of the stress corpus have
such lines, 45 to two DDR3 memories and 18 to two SRAMs. On both every bus is
whole at once, with no net open and no violation. The 45 lines take 126 vias
where they took 152 with their second halves left to the router, and 133 on
the designer's board; with the lengths matched at the end of the chain
([docs/matched-lengths.md](../docs/matched-lengths.md)) their addresses arrive
within 11 ps of the clock at the one memory and 4 at the other. The 18 lines
take 60 vias, 64 before and 54 by hand, but the hand keeps all of them off the
two planes, where the step has 217 mm.

#### After a group's lanes: last hops, ties and packs

What the lanes leave is finished by the step itself, on the board
the group hands on, once its lanes stand and are locked -- each by the
chain's own router run for that job alone (`route.py`, every other net with
copper protected, so it rips nothing).

**The step's own leftovers** (`route_bus.bus_leftovers`, `_router_step`):
the nets of its buses that end at a small part and that the lay left short
of it -- a lane the plan could not draw into
the part's pads -- are routed on the group's board, each net it connects
protected; a pair with both legs among them by the chain's pair router first
(`pair_router.py`, `tests/test_622_pair_left_open.py`), at the width and the
gap the lanes give a pair, and its legs by route.py only where that has no way.
So is A SINGLE NET LEFT OPEN BETWEEN TWO BALL ARRAYS: route.py
lays it on the group's board as it stands, every lane laid held, and where
it cannot complete at the sizes asked it narrows that net alone -- a smaller
via, a narrower neck at the one place that needs it -- while the rest of the
bus stays as laid. Before any rung of the fab escalation the router takes
such a group first (`router_first`): routed again whole a rung down, the
two buses that left three address lines and two data lines open were laid
anew at the advanced tier's sizes in three rungs, 1840 s; route.py joined
the same five nets on the group's board as it stood in 27 s, one via
narrowed. A pair's legs left open between ball arrays stay the whole
route's: route.py lays a net, not a coupled pair
(`tests/test_622_group_escalation.py` 19).
**The two cheap repairs go in turn** (`cheap_first`): a lay whose only
faults are nets the router takes and supply loads its lanes cut off their
island -- either or both, no violation, no other ball walled in -- has the
cut loads tied first (`_cut_ties`, below, told the router's nets: its board
is kept where it grades clean but for them), and then those nets routed by
the router's rounds on the tied board, none of which lays the group again:
a pad its routes shut in keeps its way for the round after. With both legs
of a pair among the nets a round follows only one that joined every net and
broke no rule (`rounds_go_on`): where the pair router had no way for it
route.py lays a pair as two nets, and what
joins them against odds takes them apart, where the rung lays them side by
side (`tests/test_622_walled_pad_routed.py` 6, 7). A small part's pad walled
in on a pair's leg is the router's as well where a bus of the group has laid
that leg: no pair is left to lay there, one short track is (1 there). For one
such pad the router was not asked for seven nets left open beside it, and the
group went two rungs down. The board stands only
where it then grades clean by the step's own grade (nets open, violations,
balls walled in, the pockets the router's routes fill); else what the two
laid is thrown away and the escalation goes on from the lay. Either fault
alone is asked as before: the ties alone where `cuts_first` names the
loads, the router alone where `router_first` names the nets
(`tests/test_622_cheap_repairs_in_turn.py`). Neither is asked where the
lanes left a pocket that shuts a pad in (`pocket_shut`): more pads than ways
out, none of them of a poured net, and route.py, given the pocket's nets
together as the board stands, leaves one apart. Each of the pads has a way
by itself, so the walls tests pass them; no repair answers the pocket, and
the escalation is asked at once (15 and 16 there).
**The pads' mask openings give way before the sizes do** (`_ladder`): the
lanes keep out of the solder-mask opening of another net's pad as every step
does (`py_router/mask_openings.py`, read through `board_rules.pad_ask`). An
opening is no copper, so no net stays open for one and none is laid finer
for one: where the openings of eight pads or more ask for more room than the
clearance, the first rung is the group's own sizes with none of them kept
(`tests/test_622_group_escalation.py` 21).
**The router crosses the planes at the chain's price** (`router_args`):
route.py is given every copper layer, an inner one carrying a pour at the
price the chain's route steps give it after a bus step
(`autoroute.PLANE_FALLBACK_COST`), and a pour stays joined to its loads by
route.py's own guard (#1260): the plane nets are no nets of its call, so an
island the call could only cut is an obstacle to it, and a pour its copper
cut nonetheless -- an island it was let across, a routed net's escape inside
it -- is named by its audit (`pour_cuts`) and judged as a pour the lanes cut
is, by the step's own grade: a ball or a load with no way back into its pour
is walled in, one with a way is a later step's to join. The loads the routes
cut off their island are tied where they stand by the function that ties the
lanes' (`_cut_ties`), and a run route.py's own improvement gate threw away
for the pour alone is asked again with that gate set aside. The step judged
its lanes more mildly than its router: 21 balls the lanes of a group had cut
stood, and for five pads more that the route of its last two nets took off
their pours that route was thrown away and a bus laid again at finer sizes,
1439 s, where it stands now after 253 s
(`tests/test_622_cheap_repairs_in_turn.py` 8-14).
A net left open is reserved first in a round after: routed alone
before the others or, where the lanes took its way, found on the group's
field and kept there while the group is laid again. So is the net of a pad
that is walled in once the rungs are over, where it is the router's
(`router_first`; `tests/test_622_walled_pad_routed.py` 4). The round that stands
is the least by `router_round_key`: the nets it leaves open and, counted
with them, the nets its routes left no way in the route step's own plan
(`plan_boxed` of the round's board, less what the group's lay left none),
then its violations, then its walled balls. Those nets are asked of the
plan alone (`plan_boxed_start`'s `verdict`, KICAD_PLAN_BOXED_ONLY): a net
has no way where its first leg has none, which no other net's route
decides, so each leg is searched once and nothing is priced or kept: the
same nets on every board compared, an eight-layer board's ask 60 s where the
whole plan took 160 to 200, two of which were 164 s of a 188 s router round
(`tests/test_plan_boxed_verdict.py`). route.py may take up the
escape of a signal outside those nets and route that whole net to its far
pad, among signals that have only their escapes; a round that connected
its reserved net so, across the exits of the signals beside it, left two
of them no way and stood by the open nets alone
(`tests/test_622_router_round_key.py`). **A pocket the router's routes
fill is a wall too** (`pockets_full`, `pocket_fill`): the pads they leave
with no way out of a pocket at the sizes the chain routes at
(`pocket_ways.full`), beyond those the group's lay left, are walled in in the
round's grade, named apart as `walled.pockets`. So the router first stands
only where it fills no pocket, and a round that fills one ranks behind a
round that does not; no lesson is drawn from those pads, whose ways are
asked all at once (a pad the walls test names already keeps its lesson). Two leftover nets routed whole on the pads' layer round
both sides of a fine-pitch part left it a way for 28 of its 35 pads (30 of
34 on the lay); the round graded clean, no rung was laid, and the chain
shipped seven of that part's nets open
(`tests/test_622_router_pocket_fill.py`). **The rounds end on want of
progress** (`router_rounds_end`): once two rounds in a row that lay the
group again are no better than the best by `router_round_key` -- the
lanes' own limit (`whole_route.PATIENCE`) -- the best stands. A round
that only routes, the group not laid again, is a few minutes and neither
counts nor starts the count again (on one run the fourth of four such
rounds was the best); a better round of either kind starts it again.
Lessons alone did not end them: every round reserved the nets the round
before left open and opened others, and on one board the rounds ran to
eight, the five after the one that stood each worse than it and each
laying the group again. Ended after the fifth, the same round stands, the
step's copper and the chain's are identical, and the step took 3574 s
instead of 6496; on 18 recorded runs of more than one round the same
round stands. A way kept for a round that route.py reworked (a
held way on a net it routes) no longer ends the rounds either: every piece
found again is taken up and the rest named in the round's log and record
(`take_up_found`, `ways_left`) (`tests/test_622_router_rounds_end.py`).
The parts off an array
that are no bus of the step's (`router_buses`: a header, a flash, a
resistor array sharing a few nets with it) are routed the same way only
with `BUS_ROUTER=1`. By default they are the chain's: its route step plans
them with every other net of the board, and copper laid for them here, one
net after another and then protected, left nets of that plan with no way.

**The ties and the packs** (`route_bus._supply_ties`,
`field_ties.lay_after`). Every pad of another part on a poured net beneath
one of the group's parts that only a pour of its own layer joins gets a
track and a via of its net: beneath an array that pour is cut by every via
and lane, and by what the chain lays after. (A net poured over the faces and
the inner layers in one zone is read by its inner layers alone,
`without_outer_pours`.) With them the step finishes its
PACKS (`_packs`): the other parts a lane's net has a pad on -- a
termination pack, a pull-up. A pack's rail pads are tied by copper whatever
layer the rail is poured on (that pour is not read), and its own stubs --
the pack's pads on the lanes' nets that no copper joins yet -- are laid in
the same pass, the pass's nets planned together (`KICAD_PLAN_TOGETHER`):
the stubs come in a third of a millimetre from the rail pads, and whichever
was laid first stood across the other's way.

The pass is kept when the board grades no worse for it (`board_grade`: nets
open, violations, balls or pads walled in) and the route step's own plan
still has a way for every net it had one for (`plan_boxed`: the first round
of the plan the chain's route step makes of its nets together, on its grid
and at its sizes, ended before it routes; a net with no way in it is walled
in for that step, whatever a finer measure reads) and a place for the via
of every supply pad it had one for (`plan_boxed_start`'s `pads`: the route
step gives the supply pads their vias in that same plan, so the pass asks
the plan for them too; a rail's
tie through the one gap two capacitor pads of another rail had for a via
left that rail open at the end of the chain, on a board every other measure
passed), and the chain's own fanouts keep every escape they had
(`fanout_ask`: `chain_fanouts.py` runs `chain_after_bus`'s own main --
autoroute's plan of the board, each part's fanout ladder -- and stops it
after the fanouts; asked of the board as it stood, and of the tied board
only where a tie stands on the ground an escape takes, `_fanouts_lost`. A
tie past the ends of two pads of a small four-sided part took their stubs:
the chain kept the part's next rung, routed the whole board on its fine
grid for it, and a rail shipped open). The plan is asked of the tied
board while that is graded, and the fanouts of either board while the
plan runs -- each check a process of its own beside the step's
(`plan_boxed_start`, `beside`: `SIDE_PROCS` of them at most, a grade's
`check_drc` runs among them), since none reads another's answer. Of the
board as it stood the plan is asked only where the tied board's names
somebody, who may have had no way before either: on a board of 943 nets
the two plans were 880 s of the ties' 943, and on 15 boards of 18 the
second named nobody. Where nothing is tied nothing is asked. What the ties
cut off, wall in or leave no way is answered by the measure that named it,
and the rest graded again, `TIE_LAPS` times at most (`_tie_gate`, the gate
of the supply cuts' ties as well). A supply load of another rail that a tie
cut off its island is tied too, by its own way with every tie standing
(`field_ties.ways`); one with no such way has the ties standing on the way
the grade counted on taken out (`supply_way`: the rooms and via places of
the grade's own test, each tie measured against them, `field_ties.on_way`).
A ball or a pad walled in loses the nearest tie piece whose copper taken
away frees it, by the cage's own question (`_cage_ties`); a net left no way
in the plan, or a supply pad left no place for its via, the ties on the way
the plan found for it on the board untied (`plan_boxed_start`'s `ways`; a
pad's own rail's ties stand), and a pad the ties join to its net by copper
(`field_ties.tied_by_copper`) no loss at all -- the plan asks a via of a pad
joined to nothing, and read a tie ending 19 um off its via's centre as
joining nothing, which threw an 8-layer board's whole pass away; an escape the chain's fanout of a part lost,
the ties on the ground that escape takes on the board untied
(`_escape_ways`). A tie goes by the piece (`pieces_of`: a rail
run pad to pad a piece a span), and no distance round a pad decides which.
What that leaves of the copper the piece met, joined to nothing -- its
removal changes no join among its net's pads, the board read as the pass
that laid the ties read it -- goes with it (`left_joining_nothing`: of a
stub to a test point a take-out took the run from the lane and left a via
and two runs on the pad). The pads tied are counted on the board as it
ends, those the ties join to a pad of their net that was not being tied
(`tied_by_copper`, check_connected's test): copper merely touching a pad
does not tie it, and a via whose barrel overlaps it does.
The nets that plan has no way for on the group's board as its lanes left it
are named in the log (`tests/test_622_supply_ties_packs.py`,
`tests/test_622_tie_gate.py`, `tests/test_622_tie_takeout_remnants.py`).

**The pads elsewhere** (`route_bus._other_pads`), last of all, on the board
the group hands on. The lanes join a bus's own parts, and the grade asks no
more; a net of theirs may have a pad on another part too: the resistor a
clock ends on, a second chip on the line, a test connector. Such a net gets
the way it has in the plan of ALL nets, the chain's route step's own
(`plan_boxed_start`'s `lay`, KICAD_PLAN_COPPER). Laid by themselves, four
lines to connectors across a board stood in the way of fifty others: 61 vias
more on the board, and 17 as the plan has them. One without a whole route there is given to `route.py` by itself as
the board stands (`route_alone`), and of what it lays only the way from each
such pad to the rest of its net is taken (`pad_join`). No lane changes. What
a way shuts in is asked for WITH it, on the board without that way, and laid
too: asked alone after it, the one pad had none left. Kept where the board
grades no worse. Else without the net that lies nearest to each pad shut in, as the
others were laid, a grade and no more routes: those left out are the route step's,
which plans them with all other nets. Where they leave a net open or break a rule
together, each net's by itself (`tests/test_622_other_pads.py`).

**The nets the lanes shut in** (`route_bus._shut_out`), after them. Some nets
have a way in the route step's plan on the board the group came in with and
none on the board it leaves: a ball's line to its resistor, a connector's
pin to a test point, one to three on 4 of 24 boards. The step's own test for
walled balls passes them, since it asks for a way at the finest via of the
last rungs, and by then every other net lies. No later step may move a lane.
Here the lanes are the step's own still (`let_out`), and their locks are off
while the question is asked (`lanes_free`: each bus hands its lanes on locked):
`route.py` joins such a net as the board stands, and where it cannot, asks for
it together with the routes in its way (`pour_cut_exchange`, told by
KICAD_LAID_SINCE that the lanes are this run's copper). That plan is asked on the grid
of the chain's first route pass, and a pad's way out on the grid of its later ones, both as
`autoroute.py` decides them for the board as it stands (`chain_grids`, read once a step). Two or three lanes go a
track aside, in half a minute. The net itself then lies as the plan of all nets
has it. A pair's legs stay, and so does a lane that came back with four vias
where it had fewer (`over_vias`): the question is asked once more without it.
Kept where the board grades no worse.

On a board without inner layers the plan of all nets together is asked then, at
the finest sizes the chain's last passes draw, what it leaves out (`joint`,
`plan_leaves`). Each asked by itself, the nets and pads of a lay had a way where
the board shipped open, and a rail had none where it ended whole. Of 31 lays of the
two such boards that plan told 24 right, in seconds. Where it leaves nothing out no
more is asked; where it does, what follows is, and what it still leaves then is what
the lay is judged by.

A net whose pieces the lanes have parted is asked for last, on such a board: a rail
of which two balls have a way to each other and none to the
rest. The plan's verdict took it for one with a way, and left every net of more
than six pads out; it names such a net by itself now (`parted`,
KICAD_PLAN_PARTED). It is kept only where it then lies in one piece: a rail laid
in part takes ground and closes nothing. Laid whole it may take the last way of a
net beside it: that net, whose pad the board then grades walled in, is asked for
together with it (SHUT_IN_LAPS). With inner layers a later step pours such a
rail, and it is not asked for. (A pad whose net lies whole is never counted
walled in: it has nothing left to reach.)

The balls and pins of the group's own parts on a poured net are asked too
(`pads_let_out`), where the grade has a ball cut off its pour, by KiCad's fill:
those the route step's plan has no place for a via of, and had one before the
lanes. So is every pad, whosever part it is, that the walls' grade names as left without a way
(`no_way`): a capacitor beside the lanes, whose net shipped open. On a board without inner layers they are asked for once more at the end,
and with them those of every other part (`islands`): there the ground is one pour
on the lanes' own layer, and no later step joins a capacitor the lanes cut off it. The lanes ring the piece of pour a ball was led to; what way it has left
is narrow, stands in no plan, and is often the only one of another rail's ball
beside it too. The route step gave it to whichever came first, and the other
shipped open. `pour_cut_exchange` joins these pieces alone (its `pads`), by the
least copper: with nothing moved; then, for what that leaves and for the pads it
shuts in, with the group's lanes free to go aside. No clearance is less than the
group's. Kept where the board grades no worse.

**A lay that leaves nets open or pads walled in** is asked the same way
first (`_lanes_aside`), before the group is laid again from another start or
at a finer size, a quarter of an hour each: first the whole net, where it has
no more than six pads; then each pad still walled in by itself
(`pads_let_out`); and only for what that leaves a rail of many pads whole. Two
balls of a rail of 57 pads were free with one lane a track aside. The rail laid
whole for them took the ground of so many others that four nets shipped open. A
net of the buses joined so is a lane from then on, on record and locked
(`made_lanes`). A lay that broke a rule is not asked
(`tests/test_622_shut_out.py`).

**The pockets** (`route_bus._pocket_ties`, `pocket_ways.py`), after the
ties. The walls tests ask each pad alone, at the finest a later step draws,
and a way out serves one net: a capacitor between two lanes of its layer,
one gap a track wide at the strip's end and no place inside for a via of
the chain's, has a way for each of its two pads -- the same one -- and the
chain's route step gives it to whichever net it asks first. So the bare
pads beside the arrays, none on a layer its own net pours on, are asked
TOGETHER, at the sizes the chain routes at (`pocket_ways.full`): each pad
in turn its nearest way -- to a via place of the chain's via, to copper of
its net that reaches on, to the way of a pad of its net served before it,
or out of the view -- with the ways before it standing, another net's as
copper to it.

A pocket is the room, not the part. Each part's bare pads on a layer are
asked by themselves first (`ask`), and every pad's way is kept. Of the
parts that have their ways so, those whose ways cannot stand together
(`together`: two lines nearer than a track's pitch, a line through
another's via, two vias on one place) are ONE pocket, and its pads are
asked whole, across the parts: a row of capacitors in one strip of their
layer, the other layers' lanes along the strip, each has its two ways by
itself -- the same two for every part of the row. A part whose ways cross
no other part's is a pocket by itself, and so is a part over-full by
itself: its shortage is its own. Each pad is a claimant, and the pads of
one number on a part are one; a pocket whose pads are of a single net is
none.

Where no order serves them all, the pads of the pocket's POURED nets are
tied inside it (`tie`: a stub and a via to its pour by `field_ties.way`,
the other nets' ways out held while it is searched), and the pads the way
out is left to have it laid (`way_out`: a track through the gap to the first
place past it a via of the chain's fits -- the route step's search does not
take a gap that is an exact fit, and the walls test, which asks that
search, names the pad walled in once the tie stands on the pocket's one via
site). At the sizes the group stands at, then a rung of the fab ladder at a
time for those ties alone, the project's minimums lowered to what was drawn;
kept where the board grades no worse (`_tie_gate` answers what a tie walls)
and fewer pads are left with no way. A pocket still over-full is named: its
pads join the group's grade's `walled`, and `full` apart.

What the lay teaches (`_pocket_ties`' `first`, `route_bus._lay_taught`). A
pocket still over-full THAT THE LANES MADE -- a pad of it left with no way
that has one on the board the group came in with -- has no place inside it
for a via of its poured nets at any rung: the lanes stand on every one. It
teaches the next lay those nets' bare pads. They join the pads the rail-tie
pass ties on the prepared board (`field_ties.rails_before` and `lay_rails`'
`first`, handed to the group's ends by the setting `TIES_FIRST`): a track
and a via beside each, before a lane is planned, and the lanes go round
them. The group is laid again, whole, at the same sizes (`_lay_group`: every
stage of a group, the same for both lays), and the lay made again stands
only where it grades strictly better -- nets open, violations, pads walled
in; a pocket it still leaves over-full is named in its grade. Where that lay
is the better one and leaves a pocket elsewhere, whose pads the lesson did not
have, the group is laid once more with both: each lay has to be better than the
last. A group of more than `LAID_AGAIN` lanes (256) is not laid again: its second
lay would take as long as the first. A pocket the board came with is named and teaches
nothing (`tests/test_622_pocket_ways.py`, `tests/test_622_pocket_room.py`,
`tests/test_622_lay_teaches_the_field.py`).

It teaches a second thing (`let_out_flat`, handed on by the setting
`OWN_VIA`). A supply ball let out on its own layer is free in the field; the
lanes then run on past its stub on either side, others beneath, and where no
remedy of the lay finds it a way it is walled in at the end. Such a ball, and
with it those of the group that have room for the finest via alone and those
let out flat by the same side of the part, past which the lanes run, gets a
via of its own in the next field: a round of its own on the field that lay had
(`lattice_group.solve`'s `own`), so that the lanes find it as they knew it but
for those balls. A lay that fails in nothing else -- no net open, no violation,
any other pad walled in of the net of such a ball -- is laid again so before a
finer size is tried (`shut_in_alone`)
(`tests/test_622_lay_teaches_the_field.py`).

#### Each source's buses, one group

Buses that leave one array in different directions -- a star round it --
meet near it. Routed one after another, a later bus's lanes cross an earlier
bus's routed lanes close to the array, where the earlier one left them no
room, and the bus routed first is never moved for the one after it. So the
buses off one source are ONE GROUP (`negotiated_buses.route_grouped`), a bus
alone on its array a group of one:

1. **The group's ends** ([below](#the-groups-ends-group_endspy)): each bus
   read by itself (its capture), every bus's teeth and berths and the arrays'
   fanout found by one search and laid -- the **shared field**.
2. **On the field.** Every bus is routed on the shared field at the same
   time, each by its own whole route in its own frame and its own process
   (`route_on_field`; `GROUP_ENDS=DIR`: its ends the field's, nothing fanned
   out and nothing stripped), every step of each taken with the others in
   sight. With more buses than one, their first plan is a **coupled
   solve**: each bus solves its own plan, lays it out (geometry and polish)
   round those of the buses before it in the standing order
   (`joint_own_plans`; each laid out as if alone, two buses that go round one
   corner of the array they share lay on one another from there on), and
   asks. The last to ask builds every bus's model into one CP-SAT model
   (`whole_solve.solve(joint=)`, `whole_joint.py`), each hinted with its own
   plan, and couples two buses wherever their laid-out lanes cross or come
   within a lane's pitch of each other: the two lanes take different layers
   there, or the coupling is paid for as `whole_joint.W_CROSS` (20) vias.
   Each bus lays out its share of the coupled plan before any bus's loop
   starts. Where the buses' own plans side by side break no coupling there
   is nothing to settle, and no search runs: each bus's own plan is the
   coupled one (four such searches had taken 198 to 264 s each and ended
   where they began, or 2 vias-worth lower). Where there is something to
   settle, the coupled plan is improved from the buses' own plans side by side by
   the search a bus's own solve uses, a few lanes at a time
   (`lane_lns.py`, [below](#the-solve-whole_solvepy)); with `LANE_LNS=0` by two
   searches of the solver's (`tests/test_622_joint_split.py`).
   Every re-solve of the loops after is coupled in the same way, the buses
   in step (`joint_loop_sync`): a conflict two buses' audits find is the two
   buses' to settle, not only the one that found it. In those solves another
   bus still routing is a coupling, not copper; a bus that has ended is
   copper. The couplings each coupled solve settled are held from there as
   firm layer cuts, a lane kept off the other lane's layer within
   `whole_joint.CUT_R` (0.35 mm) of the coupling. Every stage of every bus,
   from the loop's audits to the lay and the run-out via of a lane escaped
   again (`ends_reescape`), plans round the other buses' copper as
   they publish it (`joint_lanes`: plans, laid boards and each bus's own
   bench copper, in the board's frame), in a **standing order**
   (`negotiated_buses.standing_order`: a bus whose destination stands close
   in front of the source first, then the bus with the least room a lane --
   `lane_room`, the box round its lanes' exits over its lanes: many lanes
   between two arrays fill their own cross-section and cannot give, a few
   lanes to a row of pins have the board to go round by; by the lanes alone
   the smaller bus stood first, was laid blind to the larger one's plan, and
   left it a lane with no way). Of two
   buses the later plans round the earlier one's planned lanes; the earlier
   reads the later one's lanes only once they are laid, and its ends on its
   bench always. Two plans that cross on one layer are a finding in both
   buses' audits, and with both buses moving their lanes off it they crossed
   again somewhere else the round after: of 41 findings in four buses' first
   audits 35 were such crossings, and their counts went 15, 25, 61 and 13,
   19, 18 over the rounds. With one of the two standing, the first bus of
   the order had none and passed in its first round, the last one's went 10,
   2, 0, and the lay on the same ends took 2129 s with 2 nets open where it
   had taken 5931 s with 4.
   The buses **lay in turn**, in the standing order
   (`whole_route.joint_lay_turn`): one bus lays at a time, once every bus
   before it in the order has laid, and it waits for no bus after it. Those
   plan round its lanes, and round its copper once it is laid. A bus whose
   loop did not pass lays the plan its loop held, its best round's. Laid at
   the same time, a bus that passed went round the fourth round's lanes of
   one that then laid its second, and a via of one came 0.064 mm short of a
   track of the other in one run of two. The loops' stages wait in the same
   way (`joint_step_sync`): an audit waits for the polish of the buses
   before it, whose lanes it reads, and for no other. A bus that stood, its
   loop stopped on a finding of its own, had waited 551 s for the bus
   planning round it to lay, and 470 s more after a polish for two such
   buses' loops to end.
   A bus whose loop did not pass, and that waited for the lay of a bus
   whose copper is not what its loop planned round
   (`joint_moved_since`: a bus whose own loop did not pass, or one whose
   lanes its held round has a finding against), **runs its loop again**
   before it lays: from its best round's solve, that round's cuts held,
   with the buses that have laid standing as copper in its re-solves
   (`joint_final`). While another bus still routes, its
   lanes move from round to round, and a finding against them is settled in
   one place and met in another. A memory bus's loop found 7, 1, 5 and 2
   places in four rounds beside a bus still routing and stopped; run again
   on that bus's laid copper, its second round's solve passed in its first
   round, in under two minutes. The loop it ran again stands in place of the
   first where it passes or its best round has no more findings.
   NOT FOR SINGLE LANES (`whole_route.router_left`): where the lay on the
   other buses' copper -- of the plan that passed, or of the plan the loop
   held, and its mini re-route -- leaves open only single nets and made no
   violation, that lay is the round's and there is no loop again: those
   lanes are the group's router's once every bus has laid (the step's own
   leftovers, below). A memory bus's loop again on that copper ran six
   rounds and five lays of its held rounds, 1100 s, and left three lanes of
   four open; route.py joined the three in 27 s. A pair's lane open is the
   loop's, as before (`tests/test_622_router_left.py` 1-4). Single lanes the
   held round named itself had a loop again too, until the step could move
   the lanes of every bus in the way of a net left open (`let_out`): of 21
   buses it ran again for, three laid them. Nor are the loop's other rounds
   laid for single lanes (`lay_rounds`). Where it runs, THE BETTER OF THE
   TWO LAYS STANDS, by the lay's own key (nets open, violations, vias,
   copper): the held plan's lay and the loop again's
   (`tests/test_622_held_lay_stands.py`). The first set aside for good, a
   memory bus with one lane open shipped the loop again's lay with two, and
   was laid a third time a rung down the fab ladder.
3. **Merged.** OUT is the first bus's board with each other bus's nets'
   copper taken from its own board: those it routed, and those it put back
   as they came, whose escapes keep only the pieces its lanes still clear; a
   part another bus moved stands where that bus left it. Every routed net is
   protected and the reservations are lifted, so a reserved net its bus did
   not hand on is left to the rest of the chain. The poured nets the step
   laid copper of -- a plane ball's stub and via, a tie beneath a part --
   are protected with them (`protect_laid`): a later step that rips such a
   net to try one of its taps again takes that copper too, beneath the
   buses' lanes, where nothing lays it again. Each DRC violation between two
   buses' nets, or between a bus's net and another net, is named in
   `conflicts.json`. A via of no bus's net that stands in a lane there -- a
   bus moves a supply's via off its own lane's end, and the others lay
   their lanes round the place it left -- is moved clear by what it lacks,
   to a place clear of everything (`stand_clear`,
   `tests/test_622_merge_moved_vias.py`). One between a bus's net and
   another net gives the other net back (`give_back`): the copper the step laid it is taken off the
   merged board, and the net is left to the rest of the chain -- another
   net's copper the step may take up, a bus net's never. ONE OF NO BUS'S NET,
   a ball's via the shared field laid too near the board's edge or the legs of
   a pair it laid too near one another, gives those nets back the same way.
   ONE BETWEEN TWO
   BUSES' NETS gives back the net of the bus LATER in the standing order --
   the bus that planned round the other and laid after it, so the one that
   met copper it should have gone round: its copper taken off the same way,
   it stays the step's own, open for the group's router (a pair's leg the
   whole route's again). A lane's repair re-escaped a memory bus's net into
   another bus's track laid since: one via met it, and the whole group was
   laid again at the advanced tier's sizes; given back, route.py joined that
   net on the group's board in 33 s (`tests/test_622_router_left.py` 5).
4. **One round.** A bus with no capture, or a search with no field, is the
   step's result, named: no fallback.
5. **The next best start** (`_next_start`). The ends of a group are searched
   from four orders of its lanes and the best of the four fields is laid.
   They are worth nearly the same -- the second best five vias behind the
   best of some 160, in the middle of 55 fields --, and about every third
   leaves the lanes' route something that it cannot lay and the search does
   not see: a landing beside a capacitor's pad, a pair led in among small
   parts. A lay that leaves a net open or a pad walled in, which none of the
   cheap repairs answers, is laid again at the sizes asked for from the best
   start not laid yet (`group_ends.py --after`, `lattice_group.starts_left`):
   nothing is searched again, so it takes the lanes' time alone, and the
   same cheap repairs follow it. The better of the two boards stands, judged
   as the rungs are, and only what that one leaves goes a rung down. Every
   bus is laid again, the clean ones too: a start's field is one for all of
   them. (`tests/test_622_next_best_start.py`,
   `tests/test_622_group_one_queue.py` 13)

   The same where a group is clean by its own grade and its last look
   (`_shut_out`, below) names a net or a supply pad that has no way in the
   route step's plan, and no lane can step aside for it (`_other_starts`): up
   to three more lays, each from the best start left, no finer size tried for
   them, and the one that leaves the least stands; none after one that is given
   up, none on a board of more than 300 nets, where one lay is a third to half of the
   hour, and none for supply pads alone where the board has inner layers, whose
   planes the later steps join them to. Such a board ships with a
   net open, for no later step moves a lane. It is rare, none of 44 boards'
   steps. On one board of two layers eleven lays differed by a few hundredths
   of a millimetre in where its chip stands: the seven that left such a net
   or pad shipped with one open, the four that left none came out whole.
6. **The group's escalation** (`--escalation fab|board|off`, route.py's own
   flag and default). A group that still leaves the board short of clean is
   routed again a rung down the fab ladder (`escalation_ladder`): the
   lanes' track, the escapes' track and the via step down together, two or
   three rungs to the policy's floor, and the clearance never -- it is the
   DRC floor's. Nor does a track go below the `track_width` minimum the
   board's rules set the group (`region_sizes`), nor a via below the via
   rules' minimums: there the rest steps down alone. Each rung is laid from
   the start. EVERY RUN'S PITCHES ARE ITS OWN SIZES' (`rules.pitches`): the chain
   plans its rings, its handoffs and a group's mouths a lane pitch apart
   and its teeth an exit pitch apart, and the two, chosen for the chain's
   own lane, are scaled as the run's lane's slice over that lane's, never
   under one slice -- the sizes asked for and every rung alike. NO ROOM AT
   THESE SIZES: a bus net the field gives no end at one of its arrays ends
   the group's ends there where a rung is below (`--rungs-below`, `NO_ROOM`), and
   where none is the field stands with the lanes that have ends and the
   rest handed on, named, to the step's router (`lattice_group.handed_on`,
   `bus_leftovers`): no lane without an end routes nothing of its group
   (`tests/test_622_lattice_no_end_exit.py`). So does a ball array in which no
   track passes between two vias of those sizes (`negotiated_buses.no_line`), a
   designer's 0.6 mm vias at 0.8 mm pitch, before anything is read or searched:
   the search of the ends broke off there, and every bus of the group was
   handed on as it came. THE BUSES
   THAT FAILED ALONE (`_failed_buses`, `_bus_rung`): where the board that
   stands has nets open by some of the group's buses and nothing else
   amiss, a rung routes those buses alone -- their nets put back as the
   board came with them, their ends, their balls' fanout and their
   lanes at the rung's sizes -- on the board the other buses' copper
   stands on, kept as it is. Routed again whole, a rung laid every bus
   anew, and a bus clean a rung up came back with a net open at the finer
   sizes: each bus clean at some rung, never all at one. On that board a ball the
   board already joins to its net asks for nothing, and the buses' captures
   are made with their arrays bare (`_bare_arrays`). The
   whole group again where nothing stands yet, where every bus failed, or
   where the result has a violation or a walled ball no one bus answers
   for. The fewest
   nets open, then violations, then balls walled in, stands; of two results
   alike, the one with fewer buses left to route again, then the earlier
   (the sizes asked for before any rung). The earlier of two alike stood
   whatever their buses: a three-bus group came in with a net open by each
   of two buses, a rung left two nets open by one of them and the other
   clean, and the next rung routed both again from the board the group came
   in with -- the bus just made clean came back with a net open, and the
   board shipped it. A rung that leaves the board clean ends the ladder,
   and a group with no result at all is not escalated -- that is the
   step's own result. A LAY THAT LEAVES MORE THAN EIGHT nets open, violations and pads walled in
   (`HOPELESS`) is offered no remedy but a finer size, and a group that leaves more
   at the last one is GIVEN UP: the board goes on as it came to the group, `given_up`
   in its summary. Up to sixteen (`LAST_ASKED`) the router is asked for first, where
   all of them are the router's, and are asked for once before a group is given up, all
   together with the lanes in their way: of ten pads walled in by 92 lanes one was
   left so. Of some 610 lays of 45 boards one left more and came out whole, by a
   finer size; four boards with 17 to 71 left spent the rest of an hour on them, and
   their lanes stood locked in the way of every net after them. Where the ends of the
   last size already leave more than eight lanes without one, none of its lanes is laid
   (`negotiated_buses.without_ends`).
   The board handed on ships as route.py ships its own
   (`shipped_rules`), where a net was routed: its project's floor lowered
   to the copper it carries, and every track and via the step laid below
   the sizes asked for, on whatever net -- a bus's, a ball's fanned out
   beside them, a supply load's tie -- in the summary's `design_rules` and
   the `Design rules [...]` line (`tests/test_bus_step_shipped_classes.py`).
   The Bus tab passes the shared Escalation choice
   (`tests/test_622_group_escalation.py`,
   `tests/test_622_lattice_no_end_exit.py`). The buses that failed are read off
   the grade's open nets by the names their own summaries give them, so a
   board whose nets carry a sheet path routes a failed bus again alone too
   (`tests/test_622_failed_buses_names.py`).
   THE SUPPLY CUTS TIED FIRST (`cuts_first`, `_cut_ties`): a group whose
   grade fails on nothing but supply loads its lanes cut off their island
   (`supply_cuts`) -- and on nets the router takes, which it routes after
   the ties (`cheap_first`) -- is not routed again a rung down. Its cut
   loads are tied where they stand, in the box between the load's piece
   of its net and its island's balls' piece (`supply_cuts`' `at`,
   `_cut_box`). Each load is
   first given ITS WAY INTO THE ISLAND (`field_ties.way`, `ways`): the
   shortest run of tie track from its pad to the fill of the balls' piece
   in that box (`supply_cuts`' `to`), on the board's own grid, every
   clearance measured against the copper as it stands -- so a neck that is
   an exact fit between two vias is taken -- changing layer at a via of its
   own net, or at a new one where one fits on every layer; another net's
   fill is no wall, the grade reads every pour after the tie. A load with
   no such way goes to route.py on its net, every other net protected
   (`field_ties._pass`), every piece it lays in the box kept; and where the
   ways leave the board not clean, the same sizes are tried by that pass
   alone. A tie that cuts ANOTHER rail's load off its island is not thrown
   away for it: that load is tied too, by its own way, and the board graded
   again (`_tie_gate`, the supply ties' gate) -- a capacitor's way had run
   across the one channel the capacitor beside it had to its own island,
   and every rung's tie graded one load walled for one tied. All of it at
   the sizes the group stands at and then on each finer
   rung for those ties alone, the project's minimums lowered to what they
   draw (`field_ties.floors_to_drawn`), and each try graded at the sizes
   the group stands at. Clean, the board stands -- clean but for the
   router's nets, the router routes them on it next and the board stands
   only where it then grades clean; else the escalation goes on as
   before. A few square millimetres of a pour took a four-bus group
   a whole rung down -- its lay done again at finer sizes -- where a few
   millimetres of track at the step's own sizes joined each load
   (`tests/test_622_supply_cut_ties.py`,
   `tests/test_622_supply_cut_way.py`, `tests/test_622_tie_gate.py`).

The groups go in turn, each on the board the one before handed on. Each bus
is its own routing step, with its own process and its own pool of threads,
so N buses take N runs at the same time. Once every bus is routed, one board
is left, OUT, and of the work directory `OUT.bus/` the logs, the events and
the summaries; `--keep-work` keeps it all, as a step that left a bus unrouted
does. Everything is written there: the step's `summary.json` (each bus's own, and the plan), and a
directory a group (`SRC-DEST_DEST.bus/`, the group's board and summary
beside it) holding `caps/`, `capture/DEST/`, `group/` (the search's output,
`shared_field.kicad_pcb` among it), `solo/DEST/` or `neg/DEST/`,
`negotiation/` (where the buses meet) and `conflicts.json`.

```bash
python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb --inproc \
    --clearance-ceiling 0.1 --track-width 0.15 --fanout-track-width 0.12 --via-size 0.45 --via-drill 0.2
```

#### The group's ends (`group_ends.py`)

Each source's buses take their ends together: every bus's teeth and berths,
and every other ball and pin of the group's parts served, laid as one field.
Every bus is then routed from those ends with no fanout and no end of its own
(`negotiated_buses.route_grouped`). A bus alone on its array is a group of
one. The step:

1. **Captures.** Each bus as its own run reads it, every bus in a process of
   its own at the same time (`route_bus --src/--dest` under `ENDS_CAPTURE`,
   `lattice_capture.py`): its nets and pads, its frame, its cut, its sizes.
2. **The board prepared.** The buses' own unlocked copper comes off it. A ball is joined to its pad beneath its array
   (`field_ties.lay_beneath`): a net of one ball whose only other pad stands
   under the array on the far face -- a test point, a calibration resistor --
   is laid whole, a stub to a via on one of the four sites round the ball and
   a track on the far face to the pad, the nets' joins chosen together. Its
   ball is then served, and the lanes go round its copper. Fanned out as a
   signal's, such a ball's escape led out to the array's edge on a layer of
   its own, and the route step found no way back in between the field's vias
   (`tests/test_622_beneath_joins.py`). And the packs' rail pads are tied
   (`field_ties.lay_rails`): a termination pack's supply pad whose rail pours
   on an inner layer alone given its via beside it now, so the lanes go round
   it.
3. **The ends and the field**, by one search on the parts' lattices (below).
4. **The buses on the field** ([above](#each-sources-buses-one-group)):
   every bus routed on that field at the same time, its ends the group's
   (`GROUP_ENDS=DIR`).

`group_ends.py CAPTURES OUT --board=BOARD` runs the ends alone on a bus
step's captures (a group's `caps/` under `OUT.bus/`, kept with
`--keep-work`), writing `group.json` and `shared_field.kicad_pcb`; with
`--after=GROUP`, the `OUT` of an earlier run on the same captures, it lays the
best start that one searched and did not lay.

#### The ends on the lattice, in one search

How the bus step finds a group's ends (`lattice_group.solve`): every part of
the group is read as a lattice, one search lays everything that needs copper
there, and the field is drawn, read back and asked who it walls in. It writes
`shared_field.kicad_pcb` and `group.json` (each bus's plan, its frame, its
cuts), which the lay after it reads. A group has one round.

**The parts as lattices**

- **The lattice** (`lattice_array.py`). Each ball array is a half-pitch
  lattice a layer. A point is open to a track where the board's own sizes
  leave a track's centre room there, each pad measured as the board is graded
  (`check_drc.point_to_pad_distance`); the track between two open points is
  measured too, against a pad off the lattice and against a track the board
  already carries (`tests/test_622_lattice_step_cut.py`). A via may stand on
  a point that clears the pads of every layer, other vias by the via's size
  and the clearance, and no filled copper drawing of another net
  (`check_drc.FilledCopperGate`). A pad that declares a clearance of its own
  above the run's (`pad.local_clearance`) keeps another net's copper that
  much farther off, as check_drc grades it
  (`tests/test_622_lattice_pad_clearance.py`).
- **The grid the pins stand on** (`lattice_array.grid_span`). A through-hole
  connector read as a ball array carries mounting pins off its signal pins'
  grid and locating holes with no copper. The lattice's pitch is read off the
  pads with copper and its origin off the grid most of them share. A
  through-hole pin is its own via, and its drill keeps every via's hole off
  by the hole-to-hole rule, its own net's too. A bus's frame is placed by two
  of the source's pads that a number names alone (`lattice_group.frame_pads`)
  (`tests/test_622_lattice_off_grid_pins.py`).
- **A gap that holds two tracks** (`lattice_array.Array.gaps`). Where the
  board's rules leave room for two or three tracks side by side between two
  balls on the pads' layer, or between two vias beside balls on another
  layer, **with one step of the run's own grid to spare**, the lattice is
  fine along that axis: one line more between every two, a gap's lines two
  lanes' spacing apart, the spare left to the walls. A gap that holds them by
  less stays on the half-pitch lattice: copper is laid on the run's grid, and
  a fit of a few microns does not survive the hand-over.
- **What is a lattice** (`lattice_group.on_lattice`, `takes`): a ball array and
  pins in rows. A part that is neither is no end of a bus: the plan of the
  buses leaves its nets to the router, named (`route_bus.bus_plan`).
- **A row part** has a lattice of its own ([below](#a-row-parts-lattice-qfn_latticepy-opt-in),
  `lattice_array.RowArray`), and so has **a run of small two-pad parts** a
  bus's lanes end on -- coupling capacitors, series resistors: together they
  are what a connector is, two rows of pins (`part_rows.py`).
- **A ball the board already joins to its net asks the array for nothing**
  (`lattice_array.Array.served`): a via of its net that reaches the ball, or
  a track of it that ends on the ball on the ball's layer. No via site is
  kept for it and it is given no way out; its copper stays in the way, as any
  other on the board (`tests/test_622_lattice_served_balls.py`).

**The search** (`one_search.py`)

- **One queue.** Every lane of every bus with both its ends, every pair as
  one party of two legs, every other ball and pin that needs copper, and
  every pad of another part in the area -- a decoupling capacitor's beneath
  the array, a termination's, a reference's -- wait in one queue. Nobody is
  laid first and nobody is a special case after. First everybody takes its
  cheapest way, sharing allowed and dearer round by round; then they are laid
  in turn. A party takes the cheapest copper it can have as things stand, and
  whoever is in its way is put off whole and waits its turn; putting a party
  off costs how often it has had to be placed, so one with few ways comes to
  hold what it needs. Then the whole is made cheaper by the same moves, each
  kept only where the whole costs less. Its worth is told in vias
  (`one_sides.worth_of`), and a field that leaves something out says what.
- **What a part must give** (`one_search.Side`, built by
  `one_sides.read_array`): points, steps, via places, and what may not stand
  beside what. The search never asks what kind of part it is.
- **Between two parts** (`one_search.Gap`, `lane_ways.py`,
  `round_room.py`): a lane's two ends, its layer and its place in the bus's
  order are chosen together, by the length of the way past what stands there,
  the passages it takes and how many lanes fit them, and whether a change of
  layer has a place (`change_places.py`, the one reading of it for this
  search and for the lanes' solve). Two lanes of two buses cross where their
  ways meet as drawn (`one_buses.py`), and one dives there only where the
  place is farther than `whole_joint.STRETCH` from both its ends: the solve
  between the buses grants it no change of layer nearer. A search does not know
  of that at first: a field that has settled says who crosses so
  (`Search.no_room`), and the best start, where it has such a crossing, is
  searched once more, told of it from its first round on
  (`lattice_group.batches`). No other start is touched, nor a field without one.
- **Right before a part's edge** (`one_sides.right_before`, `Search.relieve`).
  Lanes that come out in front of something that stands close to the part, as
  a rule a capacitor, get away through the strip between the two, to the one
  side or the other, and no more of them than fit there. Whoever only passes
  can go outside of the thing and does not count. It is asked of a field that
  has settled: where more come out there than fit, those too many are laid
  again and the whole is made cheaper round them. A field that fills no strip
  is not touched (`tests/test_622_strip_before_part.py`).
- **Several buses** (`one_buses.py`). Each bus's own solve chooses its lanes'
  layers again and knows nothing of the others': the lanes whose layers are
  what keeps them off another bus's are held to them (`kept_apart`, the
  plan's `held_layers`), but one that has to leave its layer for a lane of
  its own bus. Where one bus begins at a part another ends at, two of their
  lanes cross where they change sides
  ([above](#lines-that-go-on-from-chip-to-chip)).
- **Pairs** (`one_pairs.py`): each leg runs by itself from its ball, at a price
  by the length, until it stands beside the other, and from there the two walk
  side by side to the part's rim. Where copper that the board holds lies between
  the two as far as the last pads, so that on the pads' layer they have no place
  beside each other before the outermost line of the lattice, one of them closes
  up along that line, where no lane runs (`Pairs.steps_out`, asked before the
  search; every other pair has the ways it had). Pairs are those the names say and
  those the project declares by net class (`net_queries.board_class_pairs`),
  spaced and drawn as their class asks (`pair_legs.py`).
- **Lanes that will be drawn out to one another** (`one_matched.py`). The bits
  of a byte have to arrive with their strobe, the addresses with their clock,
  and the last step draws the short ones out in meanders. A lane can follow so
  by about as much as it runs between its two parts, a pair by half of that.
  What a group lacks beyond it costs what a lane's own way does. Those that go
  far round pay for it, at each length all that go beyond it an equal share,
  and so does a lane that is too short, which takes a longer way of its own
  where that is to be had for less: a clock is led round where a pair's
  meanders find no ground. The whole counts it once. The groups are that last
  step's own (`match_lengths.dram_groups`), and a length is a time, told in
  millimetres of the fastest layer. Where the board has no such memory
  nothing is asked (`tests/test_622_one_matched.py`).
- **A byte on one layer** (`one_layer.py`). A designer leads the bits of a
  byte on one layer with the strobe that reads them. A track elsewhere has two
  vias that are not its fellows', and what a via delays a signal by nobody can
  tell nearer than 20 ps (Micron TN-41-13): it costs what the search asks for
  40 ps that a group lacks, some 3.4 vias. The byte's layer is the one most of
  its tracks have, and never a plane's: a lane or two run through ground or a
  supply at a price, ten side by side would cut it in two. A byte falls apart lane by lane, each going where that
  pays, but comes together only all at once: one alone finds strangers in its
  way there. So while the places are looked for, being off its byte's layer
  costs a track as much as the dearest thing it can do, a dive with a via at
  both ends; once everybody has a place it pays its own price, and those go
  that save more. It is a price and no rule: a byte that no layer can hold
  lies on two, and nobody waits for it. The lanes' own solve holds to it at the
  same price. With fewer than three layers for the lanes, solid ground left out,
  it is not asked: they would dive between the bytes. Of each byte the step says which layer it took, how many of its
  tracks run there and what the others would have cost, on the console and in
  its summary (`bytes`) (`tests/test_622_one_layer.py`).
- **The other parties** (`one_parties.py`, `pad_agents.py`): a ball of a
  poured net wants a via on its pour, one of a net no pour joins a way on from
  that via too; a pad may walk to a via's place along the lattice, share a
  ball's via, or hang on its own net's lane. A ball let out flat, on its own
  layer, into a pocket the lanes close takes a via instead
  (`one_sides.shut_outside`).
- **Every track runs in the eight directions** (`py_router/eight_ways.py`),
  also where no lattice leads it: from a pad of another part to its via, from
  a ball to its net's next pad close by, from one part's lattice over to the
  next, from a pair's pads to where the router takes over. Such a way is one
  diagonal run and one straight one. A pad has either order as a way of its
  own; each is asked what it stands in, and stands in everybody's way, as it
  is drawn. Where neither is clear there is no way: nothing is laid at the
  angle two points happen to stand at (`tests/test_622_eight_ways.py`).
- **Four orders at once.**
  The board is read once: the process that read it goes on as four copies of
  itself, each with an order of its own, and puts the state worth the most on
  the arrays it read (`lattice_group.Forks`,
  `tests/test_622_group_one_queue.py`). What all four ask alike -- the ways
  between the parts, the passages, what each lane pays with nobody there -- is
  asked before the copies are made and stands once; nobody may write to it. On
  a machine short of memory fewer copies run at a time, to the same end. Where
  a process cannot be copied -- on Windows -- each order's reads the board
  itself (`lattice_group._measure_starts`); the ends are the same. Nothing is
  searched twice. Each says how far it is while it looks (`Search.tell`, the
  `ends` stage's `progress` events). One that ends by an error is named on the
  step's console, and the best of the others is taken; only where every one
  fails does the group end.
- **How long a search goes on**: ten placings a party, 3000 at the least, counted
  from where fewer last waited, four times as many in all, and past the ten no more
  than 20000 placings: on a board of 1530 parties each takes ten times as long. Of a
  group of 129 parties on two layers all four orders settled so, after standing still
  for up to 1500 placings, two with ten a party alone. An array of 204 balls on
  two layers, where each ball without a pour has a way on to find, still had 48
  of its 453 parties waiting after ten, fewer and fewer; after 36 every one was
  served, and by fewer vias. The balls left waiting had been walled in by the
  field, and the group was laid at the next tier's sizes for it
  (`tests/test_622_one_search.py` 22).
- **What comes to nothing does not go on.** The first rounds, in which a place
  may be shared at a price that rises, stop where no lane shares any more, and
  where nobody has taken another way for two rounds on end: whoever still looks
  for a way round at a price of a hundred vias looks through everything that costs
  less, and the turns settle it in less time. A lane that has no way at all holds
  nobody up, and is asked again only once somebody has made room. And a fight for
  one place, no fewer waiting after four placings a party and 3000 at the least, is
  **set aside** where others wait for their turn after it: those who wait then are
  left without, and the others are asked. Two pins that wanted one place had kept 320
  pads and ways on, which wait till no lane, ball or pin does, from ever being asked.
  Nor is a field, laid again for a pad it walls in, searched from its start for those
  who had no way in the field before either
  (`tests/test_622_one_search.py` 23, `tests/test_622_lattice_pads_searched.py` 18, 19).
- **Which of the four is laid** (`one_sides.worth`): the one that costs least by
  the prices the search paid, which are the lanes' route's own: a via, a run on
  a plane's layer or beside small parts, a net past two vias. On two layers
  the lanes' route has no price for small parts, and a lane that must change
  its layer comes in on the other, so there THE VIAS ARE COUNTED: those at the
  ends, one for each two lanes out of order on one layer, one for a lane that
  the way round a part has no room for. Over 128 pairs of boards of one bench on
  two layers, laid with different vias, the prices had 81 in the right order,
  the count 112; on a 41-net bus it takes the start that makes 53 vias where
  they took one that makes 67. Over more layers the two order boards alike.
  (`tests/test_622_group_one_queue.py` 14)

**The field, and what it teaches**

- **A track a hair off the via beside it** runs straight, the hair a jog in
  the middle of the lattice's step, and so do a pair's two legs drawn nearer
  each other than the lattice has them.
- **An independent reading.** The state is written back to the arrays and
  audited there (`lattice_ends.settle`, `audit`), and the drawn copper is
  read back (`read_back`): a ball the drawing cuts off is named, whatever the
  search says of it.
- **Where the gap between a bus's two arrays is short, its ends on the facing
  stretches are handed to the bus's own route a point nearer their outer
  row** (`lattice_ends.short_gap_ends`, `near_trim`). Every end stands on its
  array's rim, two points past the outer row, so two arrays 3.2 mm apart left
  1.6 mm between the tips. Short is the lanes' route's own measure: the gap
  between the rims under the length that leaves a single lane's change of
  layer a place (`short_len`). The ends are searched on the rim; where the
  field is drawn and the plan written, a single lane's end on the stretch
  that looks onto the other array stands one point in, as far as its own
  copper allows (`tests/test_622_lattice_near_ends.py`).
- **Each end's front is told to the bus's own solve** (`told_front`): for an
  end on a via, the layers no part blocks so near before its exit that no via
  fits between (the plan's `end_layers`: the solve keeps that end off every
  other layer; none open, nothing is told).
- **The pads the field walls in** (`group_ends.field_walls`, the step's own
  cage test of the field as laid): the sites its lesson names are left to
  that pad's own net and the field is laid again, the search going on from
  the ways it left (`Search.go_on`), at most `WALL_ROUNDS` times. A lesson
  only restricts a site (`lattice_array.leave_sites`,
  `tests/test_622_lattice_lesson_sites.py`). The field worth the most of all
  the rounds is the one laid: every bus net with its ends before any without,
  then the fewest that must not be, then the fewest pads walled in.
- **...a supply pad shut in with a ball's escape** (`shut_by_escapes`): the
  bus's vias round it and, the last wall, another net's escape, which the
  route step may take up. It is left to the route where that escape's ball
  has another place for its via; beneath an array it often has none, and the
  pad has the lesson of any the field walls in, unless a via of its own fits
  in it or beside it. A signal's pad is left to the route: its way is no one
  via (`tests/test_622_field_escape_shuts_pad.py`).
- **...a supply pad the field leaves no way** (`group_ends.ways_on`): no via
  site its layer reaches and no via of its net, where the bare board had one
  (`tests/test_622_supply_way_field.py`).
- **...and a supply island the field cuts in two** (`group_ends.island_cuts`,
  `tests/test_622_field_island_cut.py`): each piece cut off is a join left to
  the later steps, at the price of any the search leaves them, and worth a try:
  the field goes on for it in as many placings as it has lanes, or stays as it
  was. But an island whose loads the cut parts from its
  balls -- a capacitor, a feed -- counts as a pad walled in, and the field is
  laid again for it: with the lanes across their ways the step's grade finds
  those loads cut off, and the group goes a rung finer
  (`tests/test_622_lattice_round_choice.py`).
- **A walled pad is excused** as "on a pour of its net" in the step's grade
  only where KiCad's fill joins that pad
  (`tests/test_622_walled_pin_on_pour.py`).
- **Each bus's crossings are told as both its readers count them**
  (`negotiated_buses.tell_crossings`): the ends' own count, and the pairs out
  of order its lanes' first solve reads in its frame. Told only: nothing reads
  the line back.
- **The capture** (`lattice_capture.py`). The search reads each net's two
  pads and the bus's frame, off its base board: nothing is fanned out for it.

**Measured** on recorded boards, each whole bus step and then the whole chain
after it (`awx/chain_after_bus.py`), 0 DRC violations of the step's in all:

| board | bus nets | bus step | open after the step | the finished board |
|---|---|---|---|---|
| eis | 39 | 39 s | 0 | 0 open, 249 vias |
| usbarmory | 50 | 222 s | 0 | 0 open, 495 vias |
| sechzig | 63 | 90 s | 0, one joined by the router | 0 open, 353 vias |
| orangecrab | 50 | 228 s | 0 | 0 open, 492 vias |
| h616 | 45 | 198 s | 0 | 0 open, 545 vias |
| ulx3s | 47 | 196 s | 0, one joined by the router | 0 open, 736 vias |
| kintex | 74 | 248 s | 0 | 0 open, 517 vias |
| ulx5m_gatemate | 106 | 736 s | 0 | 0 open, 753 vias |
| artix_dc_scm | 124 | 924 s | 0 | 0 open, 1340 vias |

What it does not do yet:

- **The time of a large group.** The search takes a third to half of it: five
  minutes for the ends of a board with several arrays and 119 bus nets.
- **Lanes nested round a corner.** Each lane's way is drawn taut by itself; how
  far a bundle of them spreads outside the inner ones is not seen.

#### A row part's lattice (`qfn_lattice.py`, opt-in)

The same lattice on a QFN, a QFP or a two-row connector: a row part on four
faces, read off its pads (`lattice_array.qfn_geometry`, `QfnArray`). By itself
(`qfn_lattice.py`) it is a tool to ask for; `qfn_fanout.py` lays it by default on
a board with inner copper layers ([below](#a-row-parts-lattice-qfn_latticepy-opt-in):
"In the chain"). The
lattice runs from the part's middle out to a BOUNDARY past its pads, as far as
its faces' fans need and the room round the part allows, further on a side the
lanes are headed for. Every signal pin's LANE is laid from its pad to that
boundary (`lattice_qfn.QfnLanes`), there in the order and on a layer from which
it goes on to its destination without crossing another. A signal pin is one
whose net has a pad on another part: a pin whose net no other part has (a
no-connect pin with a net of its own) has no lane, and its pad keeps every lane
off as any other pad does. A lane's exit is priced
by how far it stands from where its destination lies round the boundary, by the
runs beyond the boundary it would cross, and by the room in front of the face to
run along it. The five starts are each laid, then laid again in passes while a
lane moves, and the best is kept. Before any lane, the supply pins are served:
a poured net's pin gets a via, and a rail's run of pins gets one way out toward
its cap. A pin's fan site is kept for it while its lane is unlaid.

A pin whose net's other pads all stand right in front of its face, on the pads'
layer -- the nearest within the depth the face's fan of vias takes, every one
nearer than a change of layer needs room (`lattice_ends.short_len`) -- and that
keeps its layer by order (a decoupling net, a series part right in front) takes
no via and no lane (`lattice_qfn.FRONT_FLAT`, `front_local_pins`): it is drawn
its straight start alone, on the pads' layer, and its front -- the way straight
on to the boundary -- is kept from every other way's track on that layer and
every other net's via, so the route joins it to the pads in front on its own
layer. A via there took the room in front a neighbouring pin needed for its own.
A ground's way out that the lattice laid on the pads' layer alone, with no via,
and that ends short of its net's pads (farther than a track and a clearance from
each) is planned as before but not drawn (`lattice_qfn.RAIL_VIA`,
`QfnLanes.rail_stops`, `rails`' `stopped`): the run is left to the route and the
ground's pour, its pads bare, rather than parked in the room in front with
nothing to drop to. Any other supply's way is drawn as far as it goes, for no
pour comes to its pins. A way that ends at its cap is drawn, and on a board with
no copper layer between its outer two every ground's way is drawn (no inner
plane for the bare pins to come to).

- **The plan's places** (`lattice_plan.plan`, `lattice_qfn.PLAN_TARGETS`). Before
  anything is laid, the order on each layer is planned from the destinations.
  On the pads' layer the largest set of lanes already in order stays straight.
  On each layer beneath it, a family takes the largest set of the lanes left
  whose targets stand in their pins' order. A lane of either is headed for its
  place in that layer's order, and two of them on one layer cross only where
  their exits stand in the other order than their places. The search still
  lays every lane, and the plan lays nothing.
- **Two lattices.** A part whose nets go to a connector is laid with that
  connector's lattice beside it (`--component U1 --component J1`). Each lattice
  keeps to its half of the room between the two. Each takes where the other
  left a net for that lane's destination, place and layer. They are laid in
  turn, twice, and the route after joins the two ends.
- **Keep-outs and the board's edges.** The board's keep-out areas are kept off
  the lattice's points and via sites, the rule areas and the mask artwork
  alike, as the router stamps them (`QfnArray._keep_out`), and so are the
  board's edges as the grade reads them (outline, cut-outs, milled contours):
  no track within the edge clearance, no via site either. The room in front of
  a face is read off the real outline too (`qfn_outline_room`), so a notch or a
  plug's tongue in front of a face bounds the lattice as a rectangle's side
  does.
- **The pads it reads.** Every pad whose copper reaches the lattice's box is
  read, a long finger whose centre stands outside it included
  (`QfnArray._pads_near`), and the pads' layer is the first pad's that names a
  copper layer (a part's first pad may be a paste aperture), so a part on the
  far side is laid on its own layer.
- **Vias in solder.** A via the lattice lays in a pad or a paste opening of its
  net ships declared filled and capped (`fab_notes.via_protection_stamps`).
- **Diff pairs** (`lattice_qfn.PAIRS`). A differential pair of the board's
  (`list_nets.find_differential_pairs`) whose two pins stand side by side on one
  face is one unit, at its net class's or a `.kicad_dru` rule's width and gap
  (`pair_geometry`). The plan gives its two lanes one way, one exit layer and two
  slots side by side. The first leg is laid as a lane is, its exit priced for room
  beside it for its mate; the second within the pair's tube round the first (its
  pitch off the first's way, the ring of via sites round the first's via), its via
  beside the first's on its own side, crossing the first nowhere. At the boundary
  the two stand side by side on one layer, no lane between them, with the hand they
  arrive at their destination with: the side of its way the P leg stands on, which
  two tracks laid side by side keep from end to end. A pair bound for two pads on
  one copper layer, of a part with no lattice of its own, leaves on that layer
  where it can be laid there (`pair_dest_layer`): arriving on another, the route
  after puts a via in each pad to reach them, and a pair that arrives so may not
  couple. A pair whose pins stand the other way round crosses inside: each leg
  takes one via, the second passing the first where it dives, both out on one
  layer beneath the pads'. A pair that keeps its order has its first leg kept off
  its mate's front, the way straight out of the mate's pin to the boundary
  (`front`): run across it, the first boxes its mate in behind it, out of reach
  of the pair's tube. Every lane's exit is priced so, and the state's worth counts
  a pair not so as what must not be, after a lane with no way, and a pair with a
  leg not out as the worst a pair can stand. A pair not so is laid again together
  on each layer, either leg first; a lane left with no way may move a pair laid
  together, as a last repair. Between two lattices the first part keeps, round
  after round, whether its legs cross there, as the round before made the two
  agree. Each pair is reported (`QFN_LATTICE ... pairs`, and per pair in
  `--json-out`: its layer, its vias side by side or crossed, how far its legs run
  apart inside), with why where it is not a pair: its pins not side by side, a leg
  with no way out, legs that must cross and found no way to, out on another layer
  than its pads'. **That lay is the pair's plan, and the pair is left to the
  route** (`leave_pairs_to_route`): every other lane is laid round the plan, but
  the copper shipped is each leg's stub alone -- out of its pad on the pads' layer
  as far as its face's first row of fan vias, no via, the legs in their pins'
  order -- and `route_diff.py` couples the pair from there, with the hand and the
  layer its destination asks. The one pair kept as laid is one dived with its
  vias side by side, its legs not crossing. Its record says `drawn: stubs`, and
  `QFN_LATTICE` counts the pairs left to the route.
- **`--escalation board|fab`** (off by default). A lattice that leaves a lane
  with no way is laid again at each rung the policy allows, and the first rung
  that leaves none is kept. That rung's sizes are then declared as a net class
  on the part's lanes' nets.
- **`--cap-room`** (off). Each decoupling cap's pad keeps its nearest via site,
  and the way to it, from every lane.

```bash
python3 awx/qfn_lattice.py board.kicad_pcb out.kicad_pcb --component U1 [--component J1] [--json-out out.json]
```

`--grid MM` sets the lattice's own step; left out, it comes from the pitch of the
first part's pins.

**In the chain: `qfn_fanout.py`'s lattice method.** Its default method,
`--method auto`, lays the lattice on a board with a copper layer between its
outer two and the stub fanout on a board without one; `--method lattice` and
`--method stubs` force one, and the `KICAD_QFN_METHOD` knob sets it for every
`qfn_fanout` step that names none, so a recorded chain, autoroute and the GUI's
in-process fanout take it from one place
(`py_router/qfn_fanout/lattice_method.py`, `DEFAULT_METHOD`). The step lays the part's
lattice alone, every lane at once, at the step's sizes: its clearance,
`--width`, via size and drill, hole-to-hole and board-edge clearance. Where
lanes are left with no way it escalates LOCALLY: those lanes alone are laid
again at each smaller rung the step's `--escalation` policy allows, in turn,
every other lane and the supply copper held on the board, the clearance kept;
a lane left with no way at every rung is laid again with the lanes round it
(`AREA_PITCHES`). A face whose fan at the step's via is deeper than the room
the board leaves straight out of its lanes' pins (another part's pad there, on
the pads' layer; a pad off the face's corner is in no lane's way) stands at that
room, no nearer than the finest rung's fan needs (QfnArray's `fan_rung` rule):
every lane ends at the boundary, and one past the room ended among the parts in
front of the face, in the room the route needs to take it on (`fanout_paths`'
`room_faces`).
A poured supply pin the lattice gives no via site is left to the route,
unserved (its supply `left`), rather than drawn a lane of its own out to the
boundary with no via (QfnArray's `cut_out_poured`; a ball array keeps its
cut-out lanes).
Only the lanes that took a rung get its net class
(`lattice_rung_<part>`, `_2`, ... one a rung, above every class in priority)
rather than lowering the Default class. The clearance is a ladder: the step's,
kept where the copper clears the board at the classes the step leaves and the
board's `.kicad_dru` clearance rules (per layer, scoped by class, type or name,
track, part: `lattice_method.PairRules`, the route steps' resolver); else the
lanes whose copper breaks a class clearance or a rule laid again at it, locally,
the rest held; else (copper no lane carries, the supply's, breaks it) the
largest net class of the nets whose pads reach the lattice (the part's own and
its neighbours'), or the widest value a rule sets between two of them, over
every lane; else the stub fanout. A lane of a net that a rule reading its class
by name binds takes no rung (its rung's net class would take the net out of
that class).
The stub fanout is its backup, part by part: a part the lattice cannot model
(`qfn_geometry` None), a lattice that raises, fails its own audit or does not
clear the board (its copper dropped), and a via span all take the stub fanout
as `--method stubs` would; the lanes the lattice leaves with no way get the stub
fanout for their nets alone, kept where each net's stubs clear the lattice's
copper. The step's `--nets`, `--escape-method`, `--allow-via-in-pad`,
`--power-nets` and `--layer` are the stub fanout's and are not read; the step
names the ones it was given. Its `--grid-step` is read: every lane's tip off
that grid moves onto the nearest grid point its line reaches clear by one last
short piece at 45 degrees
(`lattice_method._grid_tips`; a pair's two flush stubs as one), and the tips
left off it are published as the stub fanout's are (`off_grid_ends`). A lane whose destination is a
far-side pad under the part's pins dives at its pin instead (a via in its pad
where pad vias are allowed, else just past it: `lattice_method._dives`); the
lattice lays no lane for it (QfnArray's rules `dive_pins`). `--extension` is a floor on
how far past the pads the boundary stands (QfnArray's `extension` rule). A part the
lattice laid is recorded (`qfn_lattice_parts` in the board's records), and a
later `qfn_fanout` step on it lays nothing. A part and its satellite (another
surface-mount row part on its side, at most 8 mm off with clear room between,
90% of whose 12 or more lanes go to the part alone) are laid together as
partners, in the first step that lays either (`lattice_method.partner_census`):
two rounds, each lattice in its half of the room, the two parts' own lanes
headed for each other's exits. A part and its stacked twin (the same chip's
alternate footprint on the other side, at the same place) have the nets they
share joined inside the body, in the first step that lays either: one via a
net, each pin's track straight in on its own layer (`lattice_array.
plan_twin_joins`), and one lane out a joined net, from the pin whose face faces
its destination; no lane of either part runs through the body. Each part's path is a
`QFN_FANOUT_PATH` line and a JSON_SUMMARY `fanout_paths` entry: `lattice`,
`lattice+stubs`, `stubs` (with its `fallback`: unmodelled, error, audit,
clearance, via-span) or `already-laid`.

The GUI's Fanout tab also runs `qfn_lattice.py` itself as an experimental option, off by default (the QFN panel's *Lattice fanout*, a child process with this command line). Its benches are `tests/stress/qfn_synth/` (see
`tests/stress/README.md`): 54 generated boards, a QFN of 15 families (0.4 to
0.65 mm pitch, square and oblong, with and without an exposed pad, 2 to 8
layers) whose nets go out round it in every order, or to one to three
connectors. `qfn_bench.py lattice` lays each and routes it.
`benches_pairs.txt` is 14 more, of 10 families that carry 2 to 5 diff pairs
(47 pairs, 0.4 to 0.65 mm pitch, 2 to 6 layers), each going to a part of two
pads or to two pads of one connector row, in an order of its own; there
`qfn_bench.py` routes the pairs with `route_diff.py` before every net with
`route.py`, and grades each pair at the lattice (`pair_exits`: out side by side
on one layer, in its destination's order) and after the route.
`tests/test_qfn_lattice.py` covers two lattices, a keep-out, the vias in
solder, a pair leaving side by side on one layer in its order, crossed or
not, a pair leaving on its pads' layer, a pair with a leg not out weighed the
worst, and a pair's first leg kept off its mate's front.

Measured on those 54 benches, `qfn_bench.py` at `--escalation fab` over three
draws of each board against the grid (`--shift` none, `0.3,0` and `0,0.7`):
6.0 nets open a draw with the lattice, 9.7 with `qfn_fanout.py`'s stubs and
17.3 with no fanout. The lattice's boards carry about a third fewer vias than
`qfn_fanout.py`'s (3,260 a draw against 4,835) and about a third of its
narrowings (1,010 against 2,850).

With the pairs laid as pairs, the 54 benches carry the same copper as before
and route the same. On the 14 pair benches, over the same three draws, a pair
leaves a lattice side by side on one layer in its destination's order at 67 of
its 75 ends (22 before), and 46 of the 47 pairs route coupled in every draw (38
or 39 before); no pair that routed coupled before routes otherwise, draw for
draw. The one left is a crossed pair between a 0.4 mm QFN and a connector, which
did not couple before either. 2.0 nets are left open a draw (2.3), with 743 vias
a draw, the pairs' own counted (747). Of the 8 ends left, one is a pair whose leg
finds no way out of a 0.4 mm QFN at standard sizes, as it found none before,
and its other end; four leave on two layers; two must cross and found no way
to. The lattice takes 1.16 times as long on the pair benches (472 s against 407
for the 14, six at a time on one machine), and 1.26 times as long on the
slowest (113 s against 90).

With the pairs left to the route (`leave_pairs_to_route`: each leg's stub
alone), the 54 benches carry the same copper as before. On the 14 pair benches,
over the same three draws, 43.7 of the 47 pairs route coupled a draw (45.0 with
the legs laid out to the boundary), 1.3 nets are left open a draw (3.0), with
698 vias a draw (685). Two pairs couple that did not (q32p65dp/mixed DP2,
q48p4dp/conn:2 DP1); three do not that did, in every draw (q32p5dp/random DP0
and DP2, q68p4dp/conn:3 DP2), and q56p4L6dp/conn:2 DP1 in two -- pairs the
lattice dives off the pads' layer, whose stubs then leave route_diff no launch
inside the lattice's field.

Each leg's stub is cut at the leg's first bend (`_stub_of`): a pair the
lattice lays as two lanes, or crosses to change its hand, bends inside its
stub's reach, and the stub cut by reach alone ended mid-turn -- one leg heading
across its mate's line -- so route_diff read the pair's hand from those ends
and could not attach its legs to them. Cut at the bend, the 54 benches carry
the same copper; on the 14 pair benches, over the same three draws, 43.7 of the
47 pairs route coupled a draw (the same), 1.7 nets are left open a draw (1.3:
one bench, q48p4dp/conn:2, leaves 0 to 3 open from draw to draw either way),
with 689 vias a draw (698).

The two stubs are then cut flush (`_flush`): at one depth along the pins'
way out, the shorter of the two straight starts, never inside the pads. Each
leg cut at its own bend left the ends staggered -- one leg bending at its pad
to close on its mate, the other running on -- and route_diff read the pair's
hand from the slanted line between them (a false polarity mismatch: a pair
left uncoupled), or laid one leg across the tip of the other's longer stub (a
clearance fault). A pair whose legs must cross keeps each leg's own first
bend, where the lattice began the crossing the route must make. Over the same
three draws, 43.7 of the 47 pairs route coupled a draw (the same), 2.3 nets are
left open a draw (1.7; q48p4dp/conn:2 leaves 0 to 3 open from draw to draw
either way), with 674 vias a draw (689).

A pair whose destination stands in front of it on the pads' layer is held on
that layer (`lattice_qfn.PAIR_FRONT_FLAT`, `QfnLanes.dest_in_front`): both
destination pads on the pads' layer alone, ahead of the pair's face past its
pads within 45 degrees of its pins' way out, and the room in front open -- no
pad of another net with copper on that layer within the strip from the pair's
pads to them, its legs' span and a track and a clearance either side wide. It
is never kept as laid dived (`kept_as_laid`): a dive put two vias between the
pair and a destination the route reaches with none, and route_diff's bare-pad
target swap laid an inner-layer stub against the partner's via. A pair whose
legs must cross is not held. On the 14 pair benches, over the same three
draws, 43.7 pairs route coupled a draw (the same), 2.3 nets are left open a
draw, with 669 vias a draw.

### How it works

The two solvers at its heart -- CP-SAT for every crossing and layer change,
HiGHS for the geometry's LP -- and how they negotiate have a page of their
own, with interactive demos:
**[CP-SAT and HiGHS in the whole route](https://drandyhaas.github.io/KiCadRoutingTools/solvers/)**.

![The bus step: the group's ends, the coupled solve and the loop](img/bus_rounds.png)

*Drawn from `docs/diagrams/bus_rounds_detail.mmd` by `docs/diagrams/render_mermaid.py`.*

| stage | decides | how |
|---|---|---|
| [**the group's ends**](#the-ends-on-the-lattice-in-one-search) | each net's tooth and berth, and every other ball's way out | one negotiated search on the parts' lattices, every party in one queue |
| [**frame**](#the-frame-whole_framepy) | the trunk, the rings round the destination, the two orders, each lane's reference path | read off the board, with the ends' far-face cut |
| [**solve**](#the-solve-whole_solvepy) | every crossing and every layer change, all lanes at once | CP-SAT, proved optimal in vias |
| [**geometry**](#the-geometry-whole_geopy) | each lane's offset along the trunk and the rings | one joint LP (HiGHS) |
| [**geometry in board xy**](#the-geometry-in-board-xy-whole_embedpy) | each lane's line and each via's place in the board's own x and y, the solve's layers and order kept | an LP a round over each layer's free space, cut into cells; a stage of its own, run in every loop round |
| [**polish**](#the-polish-whole_polishpy) | the audit's measures, met in board xy | small vertex moves, an LP per round |
| [**snap**](#the-snap-whole_snappy) | octilinear paths on the router's grid, the pairs first | a grid search per lane |
| [**audit, gate, lint**](#the-audit-the-gate-and-the-lint) | whether the router can lay it | every `plan_audit` check, nothing waived |
| [**loop**](#the-loop-whole_routeloop) | what to try next | findings back to the solve as cuts and history |
| [**the lay**](#the-lay-and-never-nothing-whole_routepy) | what the run hands back | the plan that passed, else the best the loop held; the lanes it left open planned again by themselves; a partial plan where there is no whole one |
| [**route**](#the-route-route_lanespy---plan) | the copper | the production router, each lane in its band |

#### The frame (`whole_frame.py`)

The whole route's own frame of a bench, read off the board -- no braid
corridor, branch or path:

- a straight **trunk** spine from the source's pad box through the
  destination's;
- a **ring** round the destination for each of its north and south faces,
  the far face split between them at the ends' cut (the sidecar's
  `dest_cut`, mirrored with a board turned over; without one, the middle of
  the widest gap between the far face's berths). It goes round the destination's **hull** -- its pads, the
  berths, and other parts' pads within a lane pitch and two lanes' room of
  them -- its lanes stacked across the trunk's handoff line outside it, the
  ring starting a lane pitch inside the first. A ring whose spine folds back
  along the trunk from that start (a slanted trunk to a wide destination: the
  hull's far corner sets the stack, its start past the near corner) is
  stacked again from the near corner -- the hull up to two lane pitches past
  the arrival -- out only as far as its start on the arrival line clears the
  hull. A part on that **stack** is
  passed **inside** when the ring's lanes fit between it and the
  destination's copper -- the stack packed into the gap, never inside the
  facing face's lanes -- and is one more thing the ring goes round when they
  do not (`room_inside`): a cap at the corner is gone round, a header lying
  along the face with the ring's berths behind it is passed inside. A part
  that ENDS, along the trunk, short of where the destination's copper on
  that side begins, with the stack's room between the two, is passed
  **ahead**: the ring starts past its far end (`_past_part`). Read by its
  offset from the trunk alone, a pin header lying along the trunk beside a
  group of three chips joined the hull, and the ring went round its far end:
  64 mm of ring where 40 serve, eleven lanes of 99 to 131 mm, and a third of
  the bus left open;
- a **group's** ring cut (a row part's -- a group of one -- or several parts'
  as one destination, `Group`) where the ends hand none (a row part's lattice
  hands none) is chosen by **room first, crossings
  second** (`room_cut`). Each cut off the group's front is tried, fewest
  crossings first (`Group.cut_order`), its frame built and its rings
  measured (`ring_over`, by the count of `round_room.py`): at each ring column, a
  quarter millimetre apart, the lanes present there, a lane's pitch each (a pair's
  its legs' too), go into the free runs of every layer they may take there --
  from the parts' copper out, on either side of what stands beside them, to
  the board's edge less its clearance -- less the room of every berth's via
  standing there, on every layer. A lane whose berth is no via end (on two
  routing layers every lane; on more, one whose stub carries no via) holds
  its berth's layer from its landing back to the last place the solve lets
  it change: its end room short of its berth, stepped back past the solve's
  own built-in via cuts on its ring (`ring_via_cuts`: other parts' pads at
  the lane's own place in the ring's stack, which the solve and this measure
  share); the others share the layers' runs as they may. The first cut no column overfills is taken, else the one that
  overfills least, the fewer crossings on a tie, and the frame carries what
  it measured (`cut_room`). On crossings alone a row part's lanes were sent round the
  side where the part stands against the board's edge, along a strip the
  solve then priced over on its outer layers and no via could leave
  (`tests/test_622_row_cut_room.py`). A cut the ends hand the frame
  (the sidecar's point) is taken as it is. **One plan, one frame**: the
  room is read off where the via ends stand, and a plan's via ends are then
  moved onto its layers, so the solve says its frame's cut (the plan's
  `dcut`), every bench relayed from the plan carries it in its sidecar with
  the plan's lanes (`whole_route.keep_frame_cut`, `frame_cut`), and the
  frame of that bench takes it for those lanes with nothing measured -- the
  layout, the polish, the snap and the lay are of the frame the plan was
  made on;
- the two **orders** the solve inverts: the teeth round the source, the
  berths round the destination -- two lanes at one place round a box (within
  `TIE_MM`: a stack, one exit on two layers) in the order the other end gives
  them, so a stack makes no crossing, as the ends count them;
- each lane's taut **reference path**: its chord, pushed off what it runs
  along. A track it crosses does not push it, so where it lies across a
  track of another bus on the lane's own layer it is drawn anew, the shortest
  way that crosses none (`past_tracks.py`): that bus's tracks go from the
  array the two share to a part in front of it, and the chord to a part
  behind that one lies across them all, though the layer is open round their
  outer side. Lanes that go round together share the passages out, as many
  through each as it holds; a way longer than the chord and the two vias of a
  dive is none.

Its lanes are the run's nets that start at its source: each net's source the
part of its pad nearest its tooth, the destination's own pads never one (a
dog-bone run down the channel ends nearer a ball of the destination, and its
net was read as starting there and left out of the frame, open).

A pair whose stub stands across the trunk -- a tooth on the source's side
face -- starts at the end of its end run and the run its turn onto the trunk
takes, as a ring pair lands.

A tooth on the source's **far face** -- the face its escape leaves by
(`tooth_face`), not the face it stands nearest, so an exit past the north
face beside the far corner is a north-face tooth -- goes round the source
on a **lead-in** (`lead_ins`). The trunk cannot carry a lane along the far
face: its columns stand across the spine, and that stretch runs along
them. So the lane leaves its tooth straight out of the face, runs along it
and round the corner on a 45-degree chamfer, and starts beside the side
face, where the trunk takes it as it takes a side face's lanes. Which
corner is decided by the far face's cut: the teeth north of it go round
the north, outside every lane of the north face, first in the launch order
(`perim_s`); those south of it round the south, last. On each side the
tooth nearest the corner is innermost, and the lanes nest a lane's room
apart, a pitch out of the far face's teeth and the side face's -- and
outside the copper in their way (`lead_obstacles`: another part's pad,
another net's via or track, on a lead-in's layer), as the destination's rings
go round the parts hugging it: the run along the far face, or the chamfer
and the start, moved out past it by its bar. Laid through a cap beside the
far face, a lead-in was found against it every round, and the lane stayed
open. A far-face tooth still inside the array has no way round from there,
and is refused (`FarFace`).

#### The solve (`whole_solve.py`)

Every lane's route is one coordinate: the trunk from its tooth, then its ring
round the destination (the pad box unrolled from the cut) to its berth. One
CP-SAT model decides every crossing and every layer change for all lanes at
once, proved optimal in its vias.

<details>
<summary>Details</summary>

**Crossings.**

- Every pair of lanes whose launch and berth orders disagree crosses once;
  the braid rule holds over every triple.
- A lane's crossings keep a pitch along a stayer and less along a mover's
  sweep; a pair's two crossings of opposite ways keep its turning run apart.
  On more layers than two each side of a crossing is ONE room whose size the
  mover/stayer choice sets, shared by the spacing on the crosser's layer and
  the stack at that point (as is a change's room from it): the same plans as
  a room per choice, in a model some 30% smaller that the search proves
  sooner.
- Crossing lanes are on different layers. On more layers than two a lane's
  layer at a crossing is one literal per layer, exactly one, set wherever its
  run there (run j where change j-1 stands before the crossing and change j
  does not) is on that layer -- clauses one way, no integer for the presolve
  to expand -- and the layers' rule and the spacing on the crosser's layer
  read those literals; a crosser's via near the crossing, which takes the
  stack's whole room, is forced one way only, off the same bits: the same
  plans, in a presolved model half the size. (In the crowd diagnosis, where
  a lane may break its room rule and the bits come loose from the places,
  both are read off the places.)
- No crossing and no change in the band along the source's near face, where
  the teeth stand.
- On the group's ends -- laid exactly as their moves are (the plan
  sidecar's `escape`) -- no change in either array's **face zone** -- the
  band in front of a face where the ends' own copper stands (two via rooms
  and a lane pitch) -- its own via room beyond it: inside, a dive has no room
  beside it, the neighbours not yet spread from the array (a dive in a lane
  of 3.5 mm or less laid 20-34% open, against 4-8% without). Those ends are
  checked against the solve before they are laid, so where a lane changes
  layer near the arrays is theirs to choose; other ends were never chosen
  for it, and a short lane with its crossings packed near the faces would
  have no window left for a change.

**Layer changes.**

- Up to three per lane, each a via's room from its own crossings -- the room
  of both lanes there, a pair crossing the via's lane the wider by its second
  leg.
- A single's change is a change's room from both its ends, and far enough
  along the route from a neighbouring lane's that the two vias clear the
  via-to-via rule.
- A single leaving or arriving on a surface layer may change layer right at
  its stub's end -- no end room, no stagger -- only where a via there is
  measured clear of every other net's copper on every layer. The fanout ends
  two to five nets' stubs at one point of a channel's exit, each on its own
  layer, and a via at such a point stands on the others' stubs: the lane laid
  after it had no first step to take.
- An opposite-hands pair makes at least one change where its tooth and berth
  share a layer.
- A single's end with copper across its front (the plan's `front`,
  `end_front.front`): the lane
  on the other layer across the block, its change where the via fits -- its
  end room waived down to that, and no stagger or pad cut there, that
  via measured clear of every copper on every layer. Soft,
  priced as the geometry's cuts (`W_SOFT`).
- A lane the loop's layer cut holds on the other layer across an island
  ([the loop](#the-loop-whole_routeloop), below) -- a single, or a pair:
  its legs run on one layer, its P leg's, which each of its dives flips as a
  single's changes flip a single's: its changes a via's clearance off the
  island's box on the trunk -- where a single's end room leaves none before
  the island (or after it, at a trunk lane's berth), from its stub's end, its
  end room, the face band and the stagger waived there as at a planned end;
  a pair keeps its dive room. A pair's cut read on more layers alone, a
  strobe pair found against a passive's pad on two was given its cut every
  round, planned the same, and the loop stopped not converging on it.
- **Layer walls** (`whole_cells.py`): the same cuts, known before any plan.
  Each layer's free space -- a lane's
  bar off every pad and every other net's track and via -- falls into
  **pieces** with no way between them on that layer. Where a lane's reference
  line passes from one piece to another, and no piece stands on both sides
  of that place, the lane cannot be on that layer there: it is held off it,
  firm, in the round's own solves. The pieces are those of the lane's own
  band, its line and the bus's own width either side, so a way round farther
  off than that counts as none. Without them the loop would learn each such
  place from a geometry, a round later. A candidate's check (the ends
  model's) is not told them: the pieces are cut again for every solve, and
  an ends search asks dozens.
- Soft cuts are priced `W_SOFT`, **three whole vias** -- above a dive's two,
  below a net over two -- as the search's proof reads them: at two and a
  half, a plan breaking a cut floored to the same whole number as one holding
  it two vias dearer, and stood as proved.

**Pairs and fixed obstacles.**

- A pair's end keeps crossings out of its **end connector**
  (`pairs.end_connector`: its legs converging at 45 degrees from its tips
  onto a pose on the grid), and its own layer changes beyond its **dive
  room** (`pairs.dive_room`).
- A pair's changes stay off the turns its route is known to make before any
  geometry -- its spine's and ring's corners, the handoff onto its ring --
  and beyond the turn onto an end whose stub stands more than 45 degrees off
  the route there.
- Every lane's changes stay off the stretch where its reference passes within
  a via's reach of another part's pad or a tooth outside the bus
  (`whole_ctx.foreign_teeth`), a pair's the longer by its dive's straight
  run. These are the **built-in via cuts**. Past the handoff the same along
  each ring, by each lane's own place in its ring's stack: the lanes that
  berth sooner peel off sooner, so the ones still on the ring run inside them,
  and a pad cuts the lanes whose place stands within its reach.
- Every lane's changes stay off the stretch where its reference passes within
  a via's reach of a **keep-out area** (`plan_audit.keepout_areas`: the rule
  areas with tracks not allowed, the mask artwork) -- a via's half size, the
  area's own clearance and a lane pitch -- whatever layer the lane runs on
  there: a via stands on every layer. It is not waived at a tooth's own via,
  which has no place in a keep-out either. A logo in the mask a millimetre in
  front of an array's face had three changes planned in the strip between the
  two, where four lanes of the face's layer fit and no via beside them.
- A pair whose tooth is a surface stub may change layer in the face band, at
  its tooth (its dive room kept). There the arrays' ends stand thick, so at
  each step of that window its **dive** as the pair router lays it -- two
  barrels a dive offset either side of the line, each leg's straight run
  beside them -- is tested against every other net's copper on the bench
  (`dive_clear`), and the change is cut where it does not stand clear. This
  is a plain cut: built-in cuts are waived in a tooth via's window.

**The objective**:

1. **five more vias for every via a net carries past two** on the board (its
   stubs' own and its lane's changes; a tie via the fanout laid is not counted
   toward the two, leg by leg) -- a price, never a cap;
2. the fewest vias, a pair's change one, and **a run on a plane's layer
   priced** (more routing layers than two, a signal layer among them;
   `route_layers.plane_kinds`: an inner layer whose pours cover a quarter
   of the most-poured inner layer's is a plane's, a ground plane's where the
   ground family covers most of it): a run on either plane's layer ten vias,
   whatever its length (`route_layers.GND_RUN`, `PWR_RUN`), and on a **power**
   plane's layer its length twice a signal layer's besides
   (`route_layers.PWR_X`, the excess at `VIA_MM`'s rate) -- where an inner
   routing layer carries no plane (`route_layers.inner_signal`). Where every
   inner layer is a plane's, the planes are the bus's only inner routing, and
   a run on any of them is a via: priced as planes there, a DDR bus's ends
   left one lane's crossings no room in every round's solve, and a
   four-layer board's two ground planes left its solve no plan it could
   prove. A lane takes a plane's
   layer only where it saves that much, and between plans of one price the
   planes tie (4) moves its runs off them. The group's
   ends price the same layers by the same three numbers
   (`one_sides.planes`), and so they do
   the short nets laid beside the lanes: a ball's way on to a pad close by,
   and its way out of its part for a later step, where an inner layer
   carries no plane for it to go to (`one_sides.off_planes`);
3. **history** congestion, below a via: every place an earlier round's audit
   found the plan short (`whole_gate --hot`), priced by how many audits found
   it so -- a crossing there a lane pitch square of copper, a change a via's
   patch. The first solve prices nothing.
4. **the planes**, below everything else: between plans of equal cost each
   run's layer is chosen again by the plane it would split -- a ground
   plane's dearer than a power plane's, a layer with no pour free, and among
   planes of one kind the one nearer F.Cu -- so a plan and its mirror on the
   inner layers come out the same way every time, and the ground plane is cut
   the least (`_plane_tie`: after the search, nothing the plan pays allowed to
   grow).

**Proving it.**

- **The workers:** two LP searches (the default and the strongest
  relaxation), core-based search and the objective's lower-bound search
  (`SUBSOLVERS`), so a plan's vias are proved from below.
- **The lanes' own search:** when they cannot prove it, the plan they found (else
  the first one the plan-finding workers of `FALLBACK` find) is improved by small
  searches of a few lanes at a time, every other lane held (`lane_lns.py`; the
  setting `LANE_LNS`, on unless it is 0), each on one worker under a limit of
  deterministic work, their answers taken in a fixed order. It ends when 40 of
  them in a row have gained less than a via and every lane has been in three
  since, or where the plan meets the bound the first workers proved.
- **The root's floor:** a re-solve only adds cuts and history to the bench's
  first solve, so it can do no better; the root's proof, carried in each
  solve's JSON and taken where its signature matches, floors it, and a plan
  at the root's cost is proved at once. A root is a bus's own solve's alone:
  a coupled solve proves the buses' models together, its objective all of
  theirs and the couplings' prices, and records none -- taken as one bus's
  floor, that sum left the bus's re-solve no plan and ended its loop after
  one round (`tests/test_622_joint_root.py`).
- **Unproved, still a plan:** a round's first solve, and the loop's last
  re-solve, keep a plan they cannot prove (`SOLVE_UNPROVED`). The nets such a
  plan leaves over two go back to the ends.
- **No plan, and why** (`SOLVE_CROWD`, a round's first solve): a model with
  no plan at all is solved again as its **crowd
  diagnosis** -- each lane free to break what its crossings need (their
  spacing per layer and the stack of crossers at one point, a crossing's two
  lanes on two layers, a change's room from them, the layers at its ends), the
  fewest such lanes the only price. The lanes it names (`OUT.crowded.json`, and
  in the round's log) are what the last resort leaves out first. On the zynq
  LVDS bus's 47 nets the model had no
  plan, and the diagnosis named one lane, CTRL_OUT0, in 37 s: with that
  lane's rules free there is a plan.

**Bounded in work, not time.** Counts of CP-SAT's interleaved batches, the
workers sharing no clauses; bounded by deterministic time, or sharing clauses,
one model gave a different answer on every run.

**Its work by need.** A fresh solve on more layers than two first gets a plan in
steps -- the crossings with the rule that two crossing lanes stand on two layers
set aside, then the layers alone, then the places -- each stopped at its first
answer (`FIRST_BATCHES`): the layers are what a search by itself did not find for
minutes. The bound-raising workers then run a probe of 10 batches
(`PROBE_BATCHES`): their plan meeting their bound is the solve. Else the lanes'
own search goes on from the probe's plan and bound. With `LANE_LNS=0` the
plan-finding workers do, at most 100 batches (`SOLVE_BATCHES`): on two routing
layers their complete searches alone (`finders_alone`,
`tests/test_622_finders_alone.py`), with more layers two searches of 50, the
second with two of the solver's neighbourhood searches alone beside the complete
ones (`finders_split`, `FIND_LNS_KEEP`,
`tests/test_622_finders_split.py`). Each stops sooner once the vias are
proved, and the probe once it has a plan and three of its own
model reductions in a row find no better plan or bound -- both at the end of a
batch: the proof by CP-SAT's own gap test (`absolute_gap_limit`, a whole via
less one), the stall between two batches, where the solver writes its `#Model`
lines. A search stopped from a new plan's line, in the middle of a batch, kept
whichever of that batch's plans the other workers had handed in: one model's
probe ended at three different plans in three runs side by side, and a lay
from one recorded input left a net open in about half its runs. Stopped at a
batch's end, one model stops at one plan on every run, alone or beside others
(`tests/test_622_solve_stops_reproducible.py`). With more routing
layers than two every solve of a round keeps a plan it cannot prove, and the
probe is all the bound-raising workers spend there: on the two-end bus their
bound stood at 38 from 4 s on, and given 100 batches they ran 160 s to it. A
re-solve's warm start, the round before's plan, is laid out whole first
(0.1 s there): every variable hinted, its search has a plan from the first
batch.

</details>

#### The geometry (`whole_geo.py`)

One joint LP over the trunk and both rings, columns four grid steps apart,
places each lane: its offset per column, in the solve's order, on its solved
layers, same-layer neighbours a bar apart, a via's room round every change,
inside the board and off the pad boxes. A second pass holds each lane to one
side of every island near it. What the LP had to pay for goes back to the
solve as **cuts**.

It is one-dimensional: a lane is an offset across its frame at each column,
and a via stands at the place along the route where the solve put its change.
It can move a lane sideways and nothing along the route.
[The geometry in board xy](#the-geometry-in-board-xy-whole_embedpy), below,
starts from its layout where that stage is run.

<details>
<summary>Details</summary>

- **Soft costs:** the length each column's sideways move adds (from below by
  tangent cuts, so a lane takes the **comfortable pitch**, a track more than
  the bar, wherever there is room); the bends; every neighbour short of that
  pitch, four times as steeply below halfway to the bar.
- **Its rows as they come to bind** (`lp_lazy.py`): few of them do -- a lane
  is straight nearly everywhere, and of the eight tangents a column's length is
  cut by at most two hold. The program is solved with the rows near binding at
  a start (a tangent of a length counts as near within 0.002 mm, any other row
  within 0.05), then with those its answer breaks, until it breaks none: the
  whole program's optimum, its tie-break making it one point. It starts where
  one before it ended, with that one's rows and basis, each row known by what it
  says: the second pass at the first's end, a round after the first at the end
  of the round before, and where a repair moved a few lanes the solver is there
  in a few steps. A bus's first program starts at the answer of its **sketch**,
  the same program with each lane standing at every fourth column alone and
  running straight between: that takes a tenth of the time, and says which rows
  come to bind, where the reference lines, millimetres off, do not.
- **Turns:** a lane turns at most 45 degrees a column, a pair 45 degrees per
  turning run. A lane is bounded by the free interval its reference lies in,
  outside the arrays' pad boxes grown to the line their stubs end on (the
  median stub) -- a lane whose own tooth or berth stands inside that line, on
  the trunk, by the array's pads alone: held out of the grown box, a short
  tooth among long ones was sent to the nearest interval round it, 5 mm off.
  Held a column before, a lane keeps to the intervals that overlap that one:
  a reference that runs into a box and out of its far side does not carry the
  lane across it. Where a box's corner splits the column, the lane takes the
  side of the end ahead of it -- its piece's end, a ring lane's trunk its
  place in the ring's stack.
- **Vias** stand at the solve's changes, held within the lane's own extent:
  a change the solve's grid rounds a part of a step past a stub's end stands
  at it. A via is kept off a part by the part's own extent on the via's
  column, as a lane is, not by the part's box in the frame -- a part past a
  ring's end projects onto the whole ring. A change AT a terminal -- a
  surface tooth's via at its stub's end, a surface berth's -- has a column of
  no length, so the terminal's own layer is drawn a grid step long there: the
  line had never taken it, and the lane reached its berth on the other layer
  with no via (sdi_mipi_conv's PCLK, its berth on F.Cu: the route refused it).
- **Other nets' vias in the field** the lanes cross -- the arrays' boxes and
  `FIELD_MARGIN` (5 mm) round them -- are islands on every layer, at the
  router's ring about each (`pairs.svia_reach`), as the stubs' vias beside the
  boxes are: a bus an earlier step routed drops its lanes there
  (sdi_mipi_conv's DDR3 bus south of U11, where the SDI lanes pass on the plane
  layers: one lane 0.007 short of such a via round after round, a finding no
  cut answers). The gap between two of them, or between one and a part, holds
  only the lanes that fit it as the board measures it: disc to disc, at their
  rings. Unmeasured, two vias were no gap at all, and two SDI lanes were sent
  between the DDR3 bus's CK_P and A13 vias, 0.647 mm inside their rings where
  two lanes need 0.667: every polish left both short there. Two islands are
  told apart across the lanes by their middles, never by their boxes along the
  frame: two discs slanted to it have boxes that overlap there where the
  copper leaves a gap, and two vias 0.67 mm apart, no lane's room, overlapped
  by 0.004 and were never measured -- a lane on each of two layers was sent
  between them, the loop did not converge, and both stayed open.
- **Islands:** one split per island and layer, in the lane order, pinned by
  the lanes' own ends -- an end beside the island's box to that side; an end
  INSIDE its box, between its pads, only by the island's copper on the end's
  own column: to the side of it the end stands on, to none where none of it
  stands across that column within reach (`corridor.end_side`). Read off the
  box's middle, a shield footprint whose two header rows stand either side of
  the source array pinned every tooth on the array's far half to the far end
  of a 36 mm header, and six lanes to a PHY went round it and back: 74 to
  101 mm each where the hand-routed board's run 53. Held by their own column
  they pass the header's near end, and that bus's fifteen lanes went from
  1177 mm to 984 (the hand-routed board's: 1021). An island is a part, or parts no lane can surely pass
  between (`whole_ctx.part_islands`). A two-pad part whose pads stand a lane
  apart, one beside the other ACROSS the lanes of its home frame, is two
  islands, and a lane may run between them (`corridor.pads_across`); a part
  of more pads stays one -- decided pin by pin, a lane wove through a
  header's row -- and so does one whose pads lie along the lanes, where
  "between" crosses the part's axis (K51's C12). The geometry writes the
  islands it held lanes to, and the polish names its flips by them. The rows hold a lane over its whole
  piece but its own tooth and berth, and a pair's via off an island by its
  barrels' reach. A round pad or hole is held off as the cross of two
  rectangles that covers it (`corridor.round_cover`), reaching 0.22 of its
  radius past it at the corners where its box's square reached 0.41.
- **One side on the board:** which side of a part a lane passes is decided
  once, not per frame. A part's **home** is the frame that sees it whole,
  nearest its spine; a lane that meets the part in two frames -- the trunk and
  a ring, at the corner where the one hands its lanes to the other -- takes the
  home frame's split, else that of the frame it meets the part in over most
  columns, and every frame holds it there (`corridor.decide_sides`,
  `side_carry`): both frames' offsets run the same way round a part a lane
  travels past. Decided in each frame, the trunk and the ring could send one
  lane past the part on opposite sides, the handoff crossing the part between
  them -- and a flip flipped both.
- **A row of vias, one side:** other nets' vias whose rings leave less than
  two lane strokes between them are one row, and a lane passes the whole row
  on one side -- the side of its first pass's mean offset against the row's
  middle (`whole_geo.static_sides`). Each via given a side of its own, a lane
  was sent above one via of a part's dog-bone row and below the next, through
  a ring gap of 0.06 mm.
- **A lane drawn past another bus's tracks** has its sides read off that line,
  not off the first pass, which knows of nothing that stands there: told by
  the one to pass south of those tracks and by the other north of the part
  just behind them, it went through both.
- **Each column measured on its own line:** a part's rows hold a lane off
  where that column's offset line meets the part's pads (`corridor.line_extent`),
  within the frame's box of the part and the lane's reach; the box of its four
  corners projected into a slanted or bent frame is far larger than its
  copper. Every column of a piece is held, the handoff's included.
- **Pairs** run straight for the pair router's straight run either side of
  each dive; a dive within reach of its fixed end runs straight from the end
  through it.
- **Trunk to ring:** a ring lane's trunk ends on its ring's side of the
  ring's start (`ringside`, elastic): the frame starts each ring outside the
  destination's corner and the parts hugging it, and a trunk end inside it
  lies behind the ring's first column, where the ring cannot see it. A lane
  that goes on to the near face keeps to the other side of every ring's start
  from the handoff's column to its own end (`corridor.inside_rings`, the same
  rows): past the handoff a ring's lanes are in their ring's columns, and no
  row of either frame holds them apart from a lane still in the trunk's. One
  that came in aslant from a side face of the source was still on the ring's
  side of the start there, and a ring lane that had crossed it on another
  layer took its layer a millimetre into the ring, across it. The ring
  piece enters where its trunk ends, re-anchored after the first pass, its
  offset tied to the trunk's end offset at the trunk's last column; the
  columns the re-anchoring adds are held off the parts like every other, at
  offsets between the trunk's end and the first column the pass laid. The tie
  is exact across the ring; along it the two ends stay apart by the half
  column the ring's first column rounds to and the second pass's move from
  the end it was tied about, and that stretch is drawn. A layer change up to
  the ring's handoff is the trunk's and a later one the ring's, and each piece
  reads its layers that way (`corridor.piece_u`): a ring piece entering short
  of its ring's origin read the trunk's last change again -- the zynq DDR's
  DQ1 drawn F, B for 0.18 mm, F, two vias 0.15 mm apart.
- **Drawn as its own lines:** at a spine corner a lane's two legs meet where
  its own two lines cross, and a column past the crossing is not drawn
  (`Spine.lane_line`). A lane inside a corner lies, near it, beyond where its
  leg's line meets the other's -- sooner where its offset grows into the
  corner -- and drawn through every column it stepped past the corner and
  back.
- **Cuts** for the solve: an island a lane could not be kept off, a change it
  could not give its room, a pair's dive it could not lay straight.
- **The solver:** the LP goes to HiGHS as its **dual**, the lanes read back
  from its multipliers; the interior point is capped at 500 iterations, past
  which the dual simplex solves it. `detmath`'s tie-break makes the optimum
  one point.

</details>

#### The geometry in board xy (`whole_embed.py`)

The same plan -- the solve's layers, the order of the lanes that share a
layer, each via's side of every other lane -- fitted into the board's free
space in x and y, **with the vias free**. The geometry above can only move a
lane sideways: a via the solve put where the board has no room for it is a
via cut, and a solve again. Here a via is a point on the board like any
other, and may move along its lane to where there is room.

It is a stage of its own, run on a geometry of the same solve, and it writes
what `whole_geo.py` writes, so the polish, the audit and the snap read it as
they read that (the bench from `BENCH`, `NETS` and `DEST`, as
[every stage reads it](#running-it)):

```bash
python3 whole_geo.py SOLVE.json GEO.json                                   # the layout it starts from
python3 whole_embed.py SOLVE.json EMBED.json --ref=GEO.json --draw=EMBED.png
```

The loop runs it every round, between the geometry and the polish. What it
still lacks is in the
[TODO](#next-the-whole-route-whole_py).

<details>
<summary>Details</summary>

- **Cells.** A layer's **free space** is where a lane's centreline may
  stand on it: inside the board, a lane's bar (half a track, the clearance
  and half a grid step) off every piece of fixed copper on that layer -- off
  an array's own box half a track, its teeth and berths standing on that
  line. It is cut into triangles on the fixed copper's own corners, the
  **cells**: no corner of a cell stands in open space, so the cells a lane
  passes through say only which side of each piece of copper it passes. The
  vias have a free space and cells of their own, a via's bar off every
  layer's copper. The fixed copper is the arrays, every other part's pads
  each on its own (a lane passes between two pads wherever the cells between
  them are free), other nets' tracks and vias (a via at the router's ring
  about it, `pairs.svia_reach`, as the geometry and the audit take it), and
  the stubs and stub vias that end on the arrays' box lines. The stage works
  in a window 4 mm round the layout it starts from.
- **Runs and their own points.** A **run** is a lane's stretch on one layer,
  between two of its ends or vias. It crosses a chain of cells and carries
  its own points: one where it crosses each cell edge -- one number, its
  place along the edge -- and free points between them (where the layout it
  starts from bends, and every three and a half pitches of a straight
  stretch), each moving **across** its lane, inside its cell. Two points in
  turn stand in one cell, and a cell is free space, so a run never leaves
  the free space. A via is a free point too, inside a cell of the vias' space
  and the end cells of its two runs.
- **Lane ends.** A lane leaves its tooth, and reaches its berth, straight
  along its stub: through its own stub's bar to the first free point of the
  layer, the stub's **mouth**, where its run begins. The straight piece
  between is the lane's own, written with it, and the lane's points next to
  a mouth are held ahead of it along the stub's way, so the two meet with no
  fold. A stub that ends in a via, or has nothing free straight ahead of it
  within three bars, has no mouth along its stub: a single lane's is then
  where its own reference line last stands in the free space, walking back
  from that end, the side it arrives by. Read from the nearest free point,
  the end of a lane on a via in a row of vias (a connector's berths a pin
  pitch apart, their bars one wall) was as near the row's far side as the
  near one, and the lane was taken through a gap of the row and back to its
  via from behind. With no free point of its own line within that reach, its
  run is read from the nearest free point.
- **A pair's via** is what the later stages lay there: two barrels either
  side of the pair's line, across **one router heading** through the via,
  and the pair router's straight run along that heading either side. The
  heading is read off the pair's lane (the router's nearest; the next either
  side where the via fits that way and not the nearest). The via stands in a
  cell of its **own** free space: the places where both barrels stand a
  via's bar off every layer's copper and both straight runs lie in their
  layers' free space. Its two runs end at the ends of the straight run,
  points that move with the via, and every other lane keeps off each barrel,
  and off each of the cells the pair router tests for the dive, by that
  one's own bar. A via whose straight run cannot be laid yet (its lane turns
  at it, or it stands too near its lane's end) is tried again after each
  round; one its lane has come to fold at is taken up and its heading read
  again. The sizes are the polish's own, each from the same rule of
  `pairs.py`, so what the polish lays there stands as laid.
- **A via with no place in order.** A via whose planned place has no room
  is set at the nearest place of the vias' free space that keeps the solve's
  order: the straight step there crosses no other lane's run on the via's
  two layers. Where there is none within reach -- the planned place inside a
  keep-out area, lanes of the via's layers between it and the area's edge --
  a single's via stands at the nearest free place all the same, and **the
  lanes between go round it** (`lanes_round`): each run the step crosses has
  its line taken round the new place on the far side from the planned one,
  the first a via's room beyond it, the next a lane pitch beyond that -- the
  sides and the order the solve has them in. Set there with those lanes left
  where they were, the via's run began on their wrong side, and the two stood
  across it on one layer in every round after
  (`tests/test_622_lanes_round_via.py`).
- **One LP a round** (HiGHS, the dual simplex) places every via and
  every lane's points together: the shortest and straightest lanes -- length
  as the snap will lay it, on the router's eight headings, and a price on a
  point off the line through its neighbours -- with every two lanes of a
  layer a pitch apart, every lane a via's room from every other lane's via
  on the solve's side of it, and vias their own distance apart. Each rule is
  a **separating line** read off the layout as it stands: a lane's point
  against the nearest stretch of each lane beside it, held apart along the
  line between the two. Every point moves at most its **trust** a round
  (0.65 of a pitch; halved where a point swings to and fro, or a via
  wanders), so the lines the round was read off still hold where it ends.
- **Priced in steps, and nothing passes through anything.** A rule may fall
  short, at a price: first the comfortable pitch (soft), then a slack of a
  tenth of the bar (a grid step at least), then the bar itself, dear. Lanes
  and vias keep a grid step more off fixed copper too, wherever there is
  room for it. But every shortfall is capped: two lanes of a layer, a lane
  and a via, two vias keep the sides they stand on; two lanes on one cell
  edge keep their order; and a via is never further out of its cells, toward
  the fixed copper, than it stands. A round whose LP has no answer inside
  those caps is solved again with the dear rules' caps lifted, and the log
  says which rules went past a cap and by how much; the stage never stops on
  a round.
- **Into the next cell.** A point pressed on an edge of its cell with free
  space beyond goes on into the next cell: a lane pushed aside bulges into
  it, crossing that edge and back. A via pressed on an edge of one of its
  cells does the same, its runs' ends with it. A point changes cell three
  times at most, a via twelve: one that has gone to and fro stays on the
  edge.
- **Pulled straight.** A run that doubles back on itself -- a stretch half
  as long again as the straight line between its two ends, with no fixed
  copper, no other run of its layer and no via in between -- is that
  straight line, where the line stands no nearer anything than its bar, or
  than the stretch it replaces did. A via that has moved drags its run
  behind it along its own way, and a lane that bulged into a cell and came
  back keeps the bulge: both are loops with nothing in them. A pull is
  another way through the cells, or takes free points with it: a stretch
  that only crosses the same cell edges in the same order is left alone,
  because where it crosses each is the LP's own unknown.
- **Only what moved.** A round's LP holds the points and vias that stand
  near where the round before moved; the rest are fixed points to it. The
  rounds end when nothing moves: 40 at most, and 20 more after each slide of
  vias (below). A layout still moving then is written all the same, and the
  log says so.
- **A via slid along its lane.** A via the rounds leave short of its room,
  or inside a bar of fixed copper, is slid along its own lane, either way and
  up to twelve pitches, to the most open place: the farthest from any fixed
  copper's bar, over the layers, and at least half a pitch more open than
  where it stands. The stretch of the lane between the old place and the new
  changes layer with it, which it may wherever that stretch lies in the
  other layer's free space and crosses no run of that layer. The rounds then
  run again from there, and a via still short after them that has not been
  slid is slid then: two such passes at most, each via once. The LP cannot
  make this move: inside a corridor too narrow for a via and the lane that
  must pass it, no small step along the corridor gains anything. The lanes
  that share a layer keep their order and the plan its vias; only where
  along its lane that change stands is new, and the solve's sides of a slid
  via are no longer held.
- **Where the layout it starts from cannot stand.** Inside a bar of fixed
  copper its line is read out to the free space and the runs put a pitch
  apart. Two runs read more than a pitch apart on a cell's edge keep the
  order that line has them in; two read within a pitch of each other take
  the order the solve's braid gives them (`order_bit`), since lines that
  lie on top of each other inside a bar say nothing of their order. Round
  an array's corner two lanes of one layer lay so, the other way round over
  one stretch: ordered by where the lines stood, they crossed and crossed
  back inside the bar, no round could part them, and the gate read the two
  as teeth short of their pitch. Where an edge has no room for a pitch
  between them, two lanes still stand a hair apart in their order, never on
  one place: on one place two runs the wrong way round cross nothing as
  read, and the first round parts them across each other. Where it crosses fixed copper
  that no free cells of the layer lead round -- the two sides are separate
  pieces of that layer's free space -- the run is read as it stands, with a
  **breach**: two fixed points either side of the copper. No geometry can
  lay that lane on that layer there, and it is a finding for the solve.
- **Two runs ordered by where they go.** A place read out of a bar, or off
  a way round fixed copper the line does not take (two cells it passes that
  are not neighbours, joined by the shortest chain between them), is no
  order either. Two runs with such a place on a shared cell edge are
  ordered by where they go (`way_order`): followed through the edges they
  share to the cell they part in, the one leaving by the edge at the shared
  edge's one end is the nearer that end, and so back cell by cell; asked
  forward and backward, and no word where the two disagree (the runs cross
  between) or neither says anything. Two lanes taken round one side of
  another bus's laid track were read by their places the wrong way round on
  two edges with a corner in common: a crossing inside one cell that the
  start's count did not see and no round undid.
- **Runs read in loops.** A line through a bar has its samples read out to
  the nearest free place each on its own, and where two lie either side of
  a wall the chain joining them goes round the wall's end and back: a run
  comes round to a cell it has passed. A run that crosses another of its
  layer as read and has such a loop is read again with its loops cut, the
  two runs of a crossing together where both have one, and kept so only
  where the layout as spread then has fewer crossings. A loop that crosses
  nothing stands: the lanes beside it are read round the same copper the
  same way, and cut alone it would cross them.
- **Two runs crossed as read.** Two runs of a layer that cross inside one
  cell of the layout as read have their own points given up where they are
  crossed: from a point's spacing before the first place they cross in that
  cell to as far past the last, each run then straight across the stretch
  (`uncross`). Where that leaves them crossed a longer stretch is given up,
  at last the whole cell, and a give-up is kept only where the layout then
  has fewer crossings than before. A cell is as large as the open board
  between pieces of fixed copper: where one spans the bend of a whole bundle,
  two runs laid straight across it cut through every lane inside the bend,
  and the rounds, which pass nothing through anything, cannot part them.
- **Where a passage has no room.** Before the rounds, a passage between two
  pieces of fixed copper that holds fewer lanes on a layer than were read
  through it has an end run of it taken another way through the cells: round
  the far side of the copper it stood next to (`jump_edges`). A passage's
  room is the two bars' distance apart, not the length of a cell edge
  across it: between two vias a slanted edge of the mesh measured twice the
  gap. The cells a run crosses are the reference's reading of the plan; the
  braid orders lanes and vias, not which side of a piece of copper a lane
  passes, and a lane taken round it through cells no other lane of its
  layer stands in crosses nothing. The way taken is the shortest found that
  crosses no run of its layer, passes no other lane's via on its other
  side, and goes through passages with a grid step to spare. Two lanes of
  a three-part bus were read on one inner layer through the one gap between
  two of the bus's own berth vias, 0.45 mm that holds one: no round could
  part them, no layer cut answers a via, and the whole solve had no plan
  with the two on different layers there. One now goes round the far via,
  and that bus's loop passes in its second round. A way with no room to
  spare is not taken: through a channel between two parts' pads that holds
  one lane to fifteen microns, a lane ended four hundredths short of both
  pads after the polish.
- **The shorter side.** The same move is then asked wherever it shortens a
  run (`shorten_edges`). Which side of a piece of fixed copper a run passes
  is the reference's reading, taken where its line stood in the copper's
  bar or beside it, and the rounds only move a run's points along the cells
  it is in: a lane read round the far side of a capacitor's pad went 1.7 mm
  round it where the near side was 0.2 mm away. Each end run of each passage
  is tried the other side of the copper it stands next to there, and the way
  is kept where it leaves the run shorter by a lane pitch at the least,
  under the rules above, through passages that have room for it with the
  runs they already hold. Only a run bent enough near the passage to gain
  a pitch is asked (`passage_slack`: the stretch the move may leave, less
  the straight line between its ends). On a seven-bus group it moved up to
  eleven runs of a bus and laid the group 2.3% shorter on each of two
  seeds, the same nets connected and no more time. `--no-shorter` leaves it
  out.
- **A run through another's point.** The count of crossings every one of
  those moves is held to reads a run that goes through a POINT of another
  run of its layer as crossed with it (`through_points`): come from one side
  of the other's line there and gone on the other. Two pieces alone do not
  show it -- a piece that ends on another piece touches it -- and a run laid
  along a cell edge passes every place another run has on that edge in just
  that way. A lane taken the shorter way round a row part's column of stub
  vias was laid so across the lane that ends on one of them, the layout read
  as crossing nothing, and the two stood on one place through every round
  after: the bus's loop stopped on that finding with one lane laid short.
  A run that ends on the point, or touches the other and turns back, has
  crossed nothing; one that lies along the other for a stretch is read
  where it leaves the other's line, once.
- **Written clean.** The written lines are cleared of folds and notches by
  the audit's own measures (a turn of more than 100 degrees; two opposite
  turns of 60 degrees or more nearer than a track and a grid step): a point
  at one is left out where the triangle it makes with its two neighbours
  holds no fixed copper, no other run of the layer and no via, and the
  straight line stands no nearer anything than its bar, or than the line
  did. A stub's mouth is never left out.
- **Findings for the solve**, in the geometry's own form: a via cut for
  each via that stands short of its room by more than half a grid step, or
  inside a bar of fixed copper; a layer cut for each breach, with the
  copper's names. Every place the slack had to be given up is listed with
  the plan (`tight`).
- **No millimetre of its own.** But for the window, every length the stage
  chooses -- a point's trust, the spacing of a lane's points, how far a via
  may slide -- is a multiple of the board's own pitch, track width or grid
  step.
- **Looking at it:** `--draw=PNG` the layout after the rounds and
  `--draw0=PNG` as it starts, exact geometry; `--view=X0,Y0,X1,Y1` a window
  of it, `--draw-cells` the cells, `--draw-points` each lane's own points,
  `--draw-ref` the starting layout's lines over it.

</details>

#### The polish (`whole_polish.py`)

The audit's own measures -- pitch, via rooms, static clearance, turns -- met
in board xy by small vertex moves, one LP per round. Each bar is the snap's
plus a grid step, so every gap the snap later splits holds a grid row. A lane
that cannot be held on its side of an island is **flipped**, and the geometry
runs again with the flip before anything is snapped.

<details>
<summary>Details</summary>

- **Static clearance** to a pad as KiCad draws it, plus the router's corner
  buffer for a single in a pad's corner zone; a pair at its legs' reach at a
  45-degree corner plus the half step its off-grid legs take. A via on the
  board (another net's dog-bone, a stitch) as the router keeps a track off it:
  its ring about the grid point it rounds to, and as far again as it stands
  off that point (`pairs.svia_reach`) -- the geometry and the audit read the
  same.
- **Shape:** the audit's fold and notch findings straightened before and
  after the rounds; the rounds stop once no vertex moves more than a
  nanometre.
- **A pair's end run** (`pairs.end_run`) laid straight and held; **its dive**
  kept clear at the three cells the pair router tests, priced at the worst
  off-grid offset its barrels can take.
- **A single's ends** stay inside the arc of router directions within 90
  degrees of its stub, so its grid path cannot fold where lane and stub meet.
- **Flips:** only a part the geometry holds lanes to one side of flips, never
  the source or the destination. **Via cuts:** a dive it cannot lay straight,
  a change it cannot give its room.
- **Held pairs:** their barrels kept off the other lanes by the router's ring
  round each; pairs not yet laid held off static copper from their poses on.
- **Every round has an answer:** a turn already past 90 degrees that the
  shape pass could not straighten (at a held vertex, a via or an end) is
  opened as far as the round's trust lets it and the rest paid (`W_FOLD`).
  Asked to open at once, a round that could not had no answer and moved
  nothing: sdi_mipi_conv's DDR3 bus's first polish stood at 452 short before
  and after.
- **No rule broken unseen:** a rule is in the LP while it stands within twice
  the trust (`MARGIN`) of its bar, as two vertices each moving the trust close
  a gap by that much. At one grid step the rules a round broke out of sight
  came back the round after, and the rounds wandered.
- **The best state is kept:** the state written is the one with the fewest
  short rules and shape faults any round reached, not the last round's.
- **Out of a pad:** a lane inside a pad has no nearest edge to be pushed off,
  so it is pushed out of the pad's whole island across its own line, on the one
  side with less of the way out, and the lanes beside it go outward ahead of it
  by their pitch rows. A via inside a pad goes out along its lane or across it,
  whichever is shortest. With no direction the row moved nothing: on the zynq's
  U4+U3 bus, OTG_DATA5 stood 1.18 mm inside R29 and C119 round after round.

</details>

#### The snap (`whole_snap.py`)

The smooth plan made octilinear on the router's grid, one lane at a time: a
grid search in a band round each lane's smooth line (length, bends, distance
from the line). The **pairs** go first and alone, moving as the pair router
does; they are then **held** while the polish fits the singles round them,
and the snap lays the singles. Where a single's change of layer has no room
beside a laid pair, the polish names it, and the loop's next solve keeps that
lane's changes out of the place (a via cut) as well as pricing where the
singles stood short; with the price alone, one via 0.02 mm inside a
capacitor's pad bar was answered by a whole new plan the solve could not
prove.

<details>
<summary>Details</summary>

**Pairs** (`--pairs`).

- **They move as the pair router does:** 45-degree turns, a turning radius's
  straight run after each, a via only on a straight run either side of it;
  each step inside a single's share of a gap costs its length again -- and
  inside a single's planned via's ring, on every layer, since a barrel spans
  the board: with its line's share alone, on its own layers, a pair laid on a
  third leaned 0.07 mm onto the site (the LVDS bus's first 32 nets: TX_D1 on
  In1 by CTRL_OUT4's dive, and CTRL_OUT4 had no path; held it off, that round
  lays every lane).
- **Its dives off the singles' lines, while it can:** a pair's via sites keep
  every single's planned line and via its share, as its legs pay to; only a
  pair with no dive clear of them is laid again without. A dive set across a
  single's row leaves that single no way past it, where legs beside the row
  cost it a jog: on an LVDS bus, one draw left three nets open that
  way, and fewer with the dives held off.
- **Keeping to its line:** a slanted line is laid as a staircase on the two
  router headings either side (`pairs.stair_spread`); beyond that and a grid
  step it pays `W_KEEP` per mm of length per mm. The plan leaves room for the
  staircase where nothing else can: a single with a pair either side on its
  layer, which the snap cannot move off either, is held that much further off
  each pair's line where it runs at a slant (`pairs.stair_dev`: half the
  smallest staircase along its heading there, no more than half how far a short
  jog runs across) -- in the geometry, the polish and the audit alike. A pair
  the plan holds (laid already, `whole_snap --pairs`) is its staircase, with
  none more to come: the polish and the audit ask no room for one of it. On
  h616_lpddr4's bus SDQS2 and SDQS3 ran 12 degrees off vertical either
  side of SDQM2, 0.40 from it as planned and 0.30 as laid, where it needs 0.34:
  SDQM2 had no path; held off, every lane of the bus is laid. A single with
  another single on one side is moved toward it by the snap, as every such lane
  there was; and a pair beside a pair is laid against the other's steps.
- **End connectors** (`pairs.end_legs`): two legs from its tips to a **pose**
  on the grid, the shortest whose legs clear everything. The pair router
  takes over at the pose with no setback of its own
  (`diff_pair_setback_floor` 0), so the plan and the router share one end.
  The dozen best poses per end (the shortest legs, nearest the plan's line)
  are searched first; where no pair of them has a body between them, the best
  of each heading the dozen lack are added (`POSE_HEADS`): the dozen can all
  stand straight ahead of the tips, where a line arriving across the escape
  cannot turn onto them. On the zynq LVDS bus TX_D4's dozen at the
  destination's south face all headed south, its line arriving at 45
  degrees: laid onto a pose heading south-west, TX_D2 to TX_D5 are laid
  where all four were refused, and the round's open nets fall from 15 to 9.
  On a generated bus of six pairs berthing on the destination's south face
  three were refused, six nets open; now every pair is laid. An end with no
  pose clear at all has no pose pair to search, and the pair is left unlaid
  (the step goes on).
- **Pose to pose**, owing the router's probe past each pose and turning as
  the pair router's own counters allow (`pairs.pose_turn_over`).
- **The crossover:** an **opposite-hands** pair -- P on one side of its
  travel at its tooth and on the other at its berth -- swaps its legs at its
  first dive with a crossover (`pairs.crossover`): 45-degree jogs, both
  barrels on one side, staggered by the least whole grid steps. The whole
  plan knows its shape before it is laid (`pairs.crossover_shape`). Its side
  keeps its barrels off the planned line of every pair not yet laid, then
  leaves the singles not yet laid the most room: on a bus of pairs alone the
  singles' room ties both sides, and a crossover laid on the next pair's line
  left that pair no way past.
- **A pair the step cannot lay** sends its change nearest where it got stuck
  back to the solve as a via cut, a jog's room wide.
- **A change with no room where the plan put it:** a lane, pair or single,
  that cannot be laid with each change within `RVIA` (two lane pitches) of the
  plan's has one try more within `RVIA_WIDE` (three times that), each layer's
  run as much farther along the lane. On the zynq LVDS bus the polish left
  dives short of their room, and every cell within `RVIA` of TX_D3's and
  RX_D4's planned dives was taken -- their nearest sites 1.30 and 0.86 mm on.
  A pair laid so is two nets connected; the audit still judges it.

**Singles.**

- **Start and end where the router does:** at the grid point nearest its
  tooth and berth, wherever a track fits; an off-grid terminal joins the
  nearest grid point whose join folds neither against the stub nor the lane.
- **Shares:** a lane not yet placed keeps its share of every gap, so the
  lanes laid first cannot take the room the later ones need.
- **Two sweeps** then lay every lane again against the others' real copper. A
  lane the first pass could not lay is tried again with no share of another
  lane it could not lay: neither has copper, and two failed lanes each keeping
  the other's share are never laid. On the zynq LVDS bus TX_FRAME's planned
  dive fenced TX_D3 and TX_D3's fenced TX_FRAME, and eight of a round's
  sixteen pairs were left so; over thirteen rounds of the bus's benches the
  nets the snap left unlaid fall from 98 to 52, in none more.
- **A single the snap cannot lay** at its width is searched again with its
  end stretches -- the face band at each end along its line -- read at the
  width the lay may narrow a track to (the fab escalation's first rung, never
  wider than the escape's stub; none under `--escalation off`). A berth whose
  exit stood 0.16 mm from another part's pad on the stub's own row left a
  lane no path in at its full width, and the held plan dropped a lane the lay
  could lay. A single still not laid is named with where its search got
  stuck, and the loop sends that place to the solve.

**What it measures against:** the router's own base map for static copper
(its pad stamps with their corner buffers, other nets' stubs and vias,
holes, the board edge), placed copper at the audit's bars, a via by the ring
the router stamps round it.

**Speed:** both searches run in the router's Rust core and only there -- a
single's (`grid_router.lane_search`, which also names where a lane with no
path is stuck) and a pair's (`grid_router.pair_search`); a binary without
them is refused. Of a pair's end connectors only those are drawn that can be
among the best asked for: every pose has a least its legs can measure, read
for all of an end's at once (`end_poses.py`). Their legs, and their clearance
of the board's fixed copper, are kept from one try of the lane to the next
(its first, its wide one, each sweep), and their clearance of the copper
placed since is measured against what stands within their reach alone.

**Looking at a lane that did not snap:** `SNAP_DEBUG=LANE` (a comma list, or
`*`) prints the map round where the lane's search stopped, each cell marked
by the stage that blocked it.

</details>

#### The audit, the gate and the lint

`whole_ctx.lanes` installs a plan in the whole route's own lanes exactly as
the router will get it. `whole_audit.py` runs every `plan_audit.py` check on
it; `whole_gate.py` passes it only when it is complete and clean with
**nothing waived**; `whole_lint.py` checks what the snap promises.

<details>
<summary>Details</summary>

**What the router gets** (`PlanLanes` on the whole frame): reservations, via
sites, bands, layer runs, search windows. A snapped lane's band is its own
grid line -- half a grid step either side, its end cells and its via cells. A
search window's edge is a board edge to the router, so the window stands at
least a via's half size, the board-edge clearance and two grid steps past the
lane's points (`connect.connect`): at 0.6 a via at the lane's outermost point
had no cell (sdi_mipi_conv's SDI_D2 on four layers, its change 1.4 mm short
of its berth, refused every round).

**The audit** runs every `plan_audit.py` check: pads as KiCad draws them --
a tilted pad measured in its own frame (`pairs.into_pad`, as `check_drc`
turns a point into it), as the geometry, the polish and the snap stamp it: on
the board's axes a 0402 turned 45 degrees read 0.111 mm clear of a via the
router and `check_drc` measure 0.063 from it, and the snap refused the via; a
single's terminal join as the router lays it; each piece's off-grid allowance;
a pair's end connectors and crossover as exact copper; a pair's dive for its
straight runs, its room from both ends and the three cells the pair router
tests; every pose for the router's probe; bands sampled on the router's grid;
a via against a pair's legs, unplated holes and every stub, and against its
own lane's other vias by the hole-to-hole rule. A shortfall of a
quarter of the router's grid step or less is a near-miss, not a finding: the
grid snap or a nudge moves a lane or a via that near its bar off it. Each
check counts its near-misses on a `NUDGE` line of their own.

**The gate** passes a plan only when every corridor member is laid, every
check is clean, and every lane's band joins its tooth to its berth.

**The lint:** grid points, 0/45/90 pieces, continuity, no reversal; no fold
where a lane meets its stub (named with its place, which the loop sends on);
a via at every layer change, and a layer change at every via -- at a lane's
end, the change from its last piece's layer to the layer its stub stands on
(the bench's plan sidecar): read between the lane's pieces alone, a lane on
an inner layer into a berth's B.Cu stub had its via there "with no layer
change", and the loop sent a clean snapped plan back to the solve; a pair's
turns, dives, end connectors and crossover as the pair router makes them.

</details>

#### The loop (`whole_route.loop`)

Every stage is fed a measurement of the one before. What the audits find goes
back to the solve as **cuts** and **history**, so a round that fails solves
again rather than stopping; side flips go back to the geometry. The loop
stops when it is not converging, or when the trouble is at the ends, which
only the fanout can move.

<details>
<summary>Details</summary>

- **Findings become history:** every audit's findings go to the solve with
  the cuts (`whole_gate --hot`: each finding's place and the lanes it names),
  so a round the geometry has no cut for still solves again.
- **Cuts and history are the loop's own.** Every re-solve of it holds them
  all.
- **Cuts that leave no plan** (together they can ask more than any plan
  gives) are kept as soft costs for that solve and the rounds after, with the
  history (`whole_solve SOFT_CUTS`), and that re-solve keeps a plan it cannot
  prove.
- **Layer cuts:** a lane -- a single or a pair -- the audit finds against an
  island on one layer, or the snap cannot lay with its search stuck within
  `SNAP_ISLAND_REACH` (2 mm) of one, is held on the other layer across that
  island from the next solve on (`lcuts` in the cut files: the island's box,
  whole_geo's `island_boxes`) -- a wall the lanes cannot go round. Not at an
  island on both layers, which no change answers, and not before a new side
  flip at it has had its round.
- **Not converging:** it stops after two rounds that do not beat the best
  score so far (how far the plan got, then its findings there). A round with
  new side flips to try is not counted.
- **Flips and cuts together:** the solve with the cuts, then the geometry
  with the flips. An island cut is dropped only where its flip was already
  given to the geometry that made it. A round whose findings give no cut but
  new flips goes back to the geometry on the same solve, its findings left to
  the flips: two lanes between a passive's pads, both flipped round it, had
  gone to a solve with nothing new to give it, which planned the same lanes
  again in three minutes.
- **The geometry in board xy:** each round's
  geometry is fitted again by
  [`whole_embed.py`](#the-geometry-in-board-xy-whole_embedpy), from that
  geometry's layout (the round's `eN.json` and `eN.log`). The polish, the
  audit and the snap then read its lanes, and its via cuts and its breaches'
  layer cuts are the round's.
- **Nothing asked twice** within a run: a stage asked again on the same inputs is
  answered from its first run (`stage_memo.py`), and so is an LP (`lp_memo.py`,
  each kind of them kept by itself).
  Both live in one process, so only `--inproc` has them.
- **The stage cache** (`stage_cache.py`) is a harness's: with `STAGE_CACHE=1` a
  stage whose script, arguments, environment and every file it read are unchanged
  is restored from disk, and so are the planned bench (`whole_ctx.plan`) and, with
  `TAUT_MEMO=1`, the taut strings. The bus step runs with both off.
- **Refusals:** a bench outside the canonical frame (`flow_frame.py`), or
  without the routing layers it is asked to plan on (`ROUTE_LAYERS`), is
  refused, not misread. A run of only some of
  the bus's lanes -- the last resort's partial -- is judged by the frame's own
  trunk, pad box to pad box, where its balls' centroids alone read a quarter
  off: a bench turned for the whole bus is in the frame for any part of it.

</details>

#### Crowded ends (`ends_findings.py`, `ends_nudge.py`, `ends_reescape.py`)

What a loop finds AT A RUN'S ENDS no solve moves: a finding the audits make
beside a face within the width its lanes stack to, or in front of it within
the band the solve keeps clear, by one test (`ends_near.py`). `ends_findings.py`
answers the loop's three questions of them: whether every lane a finding names
ends there (`--own`), whether one stands that no solve moves (`--now`), and
whether one stood two rounds running (`--repeat`). The loop stops for either of
the last two (exit 4), and the ends are repaired where they stand.

**The repair** (`repair_ends`): the round mends what one lane's copper
can, on its own bench, and runs the loop again from its solve
(`whole_route.repaired`: a loop stopped at crowded ends alone), the other
buses' lanes as that loop's last round read them (`as_read`). Each
STATIC finding the stop named is read off the stopping round's audit, the
copper it names found there:

- another net's unlocked via (a plane ball's drop), at either end: moved off
  the lane (`ends_nudge.py --via-at`), its own tracks counted on the lane's
  layer alone, and never out of a pad of its net it stands in;
- a bus lane's own unlocked via or stub track, at the teeth: nudged clear,
  0.25 mm at most (another net's via, 0.5 mm) (`ends_nudge.py`), what ends at
  it drawn to its new place by a diagonal run and a straight one, and a via of
  no bus's net taken over by the merge with its tracks;
- a small part's pad -- an unlocked two-pad capacitor, resistor or ferrite by an
  array, one the decap step itself would move: the part moved off the copper the
  lane needs, 0.9 mm at most (`ends_passive.py`). A loop these repairs move
  nothing for has up to three such parts moved that its last two rounds found in
  the lanes' way (`repair_passives`);
- anything else right past a tooth -- another net's track or pad, a locked
  via: the lane's ball escaped again (`ends_reescape.py`), on the same face
  within a millimetre of the old tooth, where the solve's order still holds.
  Its new tooth is measured against every part of a group's destination: by
  the first part alone, a lane ending at another member had its berth's stub
  read as the tooth, and the loop on the repaired ends drew it with no length.

A round whose solve has NO PLAN, its diagnosis naming an end that cannot hold its
layer, has that end repaired first: a tooth's ball escaped again off the layer
(`repair_layers`), a berth at a row part given a via in its pad, which must be
filled and capped (`ends_padvia.py`, `repair_berths`).

Every move is checked on the bench's own obstacle model and the moves chain.
A ball escaped again may lift other copper beside it, but no lane of another
bus of its group (`group_ends.every_net`).
The findings are read off the audit of the round the loop goes on from; a lane
the stop named with no finding there is read off the stopping round's audit
(`crowded_rows`), so a loop that went on past a held round still repairs what
stopped it. A finding's lanes are read by the bus's own lane names
(`lanes_of`), since a lane named whole (a net whose last name part another
net shares) holds a '/' (`tests/test_622_lane_names_slash.py`).
A pair's own end, and a finding at the berths that is not another net's via,
stand.

#### The lay, and never nothing (`whole_route.py`)

A bus's whole route is one round on the ends its group gave it
(`whole_route.chain`; `bus_ends.py` hands it the group's field and plan, and
audits them): the first solve, the loop, the lay. It hands back the best
board it laid, and lays something whenever a plan for some of the lanes
exists:

- a loop that does not pass is laid all the same, from the plan it
  held (`held_plan`: its snapped plan, else its best smooth plan snapped with
  no gate); a lane that cannot be laid stays open. The best round's plan is
  snapped and laid on that round's own bench, its via ends where its solve
  put them (more routing layers than two relay them each re-solve): laid on
  the first round's, a later loop round's plan on the zynq LVDS bus had eight
  lanes refused at their teeth and berths, 33 nets open, where on its own
  bench it leaves 13;
- the loop runs six rounds at most (`LOOP_ROUNDS`); a loop that does
  not pass, its held plan laid with nets open, lays its other rounds' plans
  too -- each snapped on its own bench, the fewest findings first, a plan the
  snap lays nothing of skipped, stopping at the first with no net open -- and
  keeps the best lay (open nets, then DRC, vias, copper): on an LVDS bus the held round
  laid 10, 3, 2 and 2 nets open where the loop's best round laid 6, 0, 2 and
  2, and on a bus of ten pairs the held round and the round of fewest
  findings each left a pair open where the third round's plan laid all ten;
- a lay that leaves a FEW lanes open -- a quarter of the bus's at
  most (`MINI_SHARE`) -- is followed by **the mini re-route**
  (`mini_reroute`): those lanes planned again BY THEMSELVES on the board that
  lay made, every other lane's copper there as copper and their own ends put
  back as the fanout left them -- the solve, the loop, the route -- and kept
  where it leaves fewer open. A whole re-solve moves every
  lane to answer two; this moves none of what is laid. A 53-lane bus whose
  loop stopped at crowded ends and whose held plan left one lane open had it
  closed in 23 s, the board's first lay with no net open on those ends; a
  bus that left two had one closed in 30 s. Its loop has a round's rounds:
  the first plan of a lone lane is made before the laid copper is met, and
  it is the round's findings -- this lane under that laid track -- that move
  the lane's via ends to a layer that is clear. A lane between two via ends,
  another layer empty between them, was left open by one round and laid by
  the second with no via more. The loop's own stop, two rounds with none
  better, ends the lanes that have no way. Its ends are put back with the
  pads they came on: a via standing in a pull pad of its own net -- a
  termination's, read off its net for the step -- is no copper met since
  (`route_bus._came_with`), and the step's clearance grades read such a pad
  as the net's (`route_bus.true_view`, `whole_route.drc_count`); every bench
  a stage reads holds such a pad as its lane's own copper too
  (`braid.own_pulls`), and a pair's stops are read off its nets' own pads,
  so a pair's pulled termination is no stop (`pairs.pair_waypoints`);
- with `route_bus.py --pack` (the setting `BUS_PACK=1`; off by default), a
  round's lay -- and its mini re-route, where one ran -- is followed by
  **the pack** (`pack_lay`; the stage `pack_lanes.py`, on `pack.py`): each
  single-net lane is pulled taut against its neighbour and laid again as
  packed octilinear copper, on a board of its own (`rN/pack/`). The packed
  board is graded as the lay is and is the round's board only where it has
  no more nets open and no more violations than the lay, which stands
  otherwise -- and only where it walls in no pad the lay left a way out
  (`pack_walls`: `route_bus.walled_grade` of the packed board against the
  lay; a lane pulled tight along a destination's ball rows took a supply
  ball's last way out). Such a pack is packed again with the lanes it moved
  within `route_bus.WALL_NEAR` of that pad held as laid (`pack_lanes.py
  --hold`), until none is walled, or the lay stands
  (`tests/test_622_pack_walled_hold.py`). A pair, and a lane the lay
  necked, stay as laid;
- when nothing was laid, the **last resort** is a partial plan on the same
  ends: the lanes the solve named left out (else three), then more, to a
  quarter and to half of the lanes -- never every lane (`partial_drops`). A
  set whose solve is refused names the next itself: the lane its own rules
  core names most is left out besides, and that set is asked before the
  larger ones (`core_next`): on a 38-lane bus every larger set was refused,
  and the core's one lane more laid 36 lanes;
- the board handed back is graded, and the run's nets' tracks on it narrower
  than the escape's stubs (a lane's necked end stretches, the lay's own
  escalation) are disclosed in the fab ledger and the `Design rules` line.

`--rounds`, `--feedback-rounds` and `--round-edits`, of a time when a bus chose
its own ends round after round, are taken so that a recorded chain replays,
and do nothing; the step says so.

#### The route (`route_lanes.py --plan`)

The production router on the plan installed in the whole route's own lanes:
the pairs first, then the singles, each in the berths' order round the
destination, every lane in its band, post-passes off.

- A pair's end connectors and crossover are laid as given and the pair router
  runs between them (`connect.connect_pair`'s `a_given` / `b_given` /
  `x_given`) -- or, where the crossover stands at an end, its pose within a
  pair's width of the end's, the two are joined leg to leg: the pair router
  refuses two poses that close (a generated bus's crossed pair, its crossover
  0.075 mm from its berth's pose, was refused in its band).
- **A pair refused in its band is tried in a wider one, then free of the
  plan, last**, after every lane has had its band. Free in its turn, ahead of
  the singles, it took the room the plan gave them: on the zynq LVDS bus one
  pair routed free 2.8 mm off its line, two more after it, and nine singles
  refused.
- **A single refused in its band** at its width is laid again in three hops
  along its planned line: its tooth's face band at the narrow width the snap
  read there, on at its own width, and its berth's face band narrow again
  (`braid.route_lane_necked`). The narrowing is in the fab ledger, and the
  run's `Design rules` line says what ships narrowed.
- Each lane alone, or all in order (`--mode seq`). `--write` writes the board
  for `check_connected` and `check_drc`. A lane whose routing raised is named,
  and the run exits 1.
- The copper is written back in the board's own frame.

#### More routing layers than two (`route_layers.py`, `relayer.py`)

`ROUTE_LAYERS` names the layers the whole route lays its lanes on: F.Cu and
B.Cu first, then the inner layers it may use (`F.Cu,B.Cu,In1.Cu`). The bus
step sets it to every copper layer of the board, the planes' included
(`route_bus.all_layers`), unless it is set already. Unset, as on a bench, it
is F.Cu and B.Cu and the route is the two-layer one: every piece below is
taken only with more routing layers than two. Every via is a through via.

- **Via ends.** An end whose stub carries a via -- a dog-bone, or a via in
  its pad -- is a via end, and its lane may leave it on any layer its run can
  lie on: the solve chooses which (`VIA_ENDS`, on with more routing layers
  than two). The stub is read back from its free end to the first barrel and
  no further than a surface pad of its net (`relayer.run_to_via`): what
  leaves the pad on the far side -- a neck to a via that ties the pad to
  another pad of the net -- is the pad's own copper. Read through the pad,
  that via made the end a via end; the solve gave it an inner layer, the
  stub and the neck were both moved there, and the pad was left with no
  copper on its own layer: the lane laid end to end in its band, the net
  open (`tests/test_622_lane_end_at_pad.py`). On the group's field each bus's solve chooses its
  ends' layers, but those of the lanes whose layers keep them off another
  bus's (the plan's `held_layers`, `group_ends.layers_free`), and those of a memory's byte pay
  for it: a lane whose ends the group gave its byte's layer is charged for leaving that layer
  what the search charged a track off it (the plan's `stay`, [above](#the-ends-on-the-lattice-in-one-search)).
  Nobody had told the solve of bytes: of eleven tracks that came in on one layer it left three
  there. Nor is anybody put into a plane so that a byte's lane can stay: where bytes pay for
  leaving, a run on a plane's layer that a lane's own ends did not take costs as much. At the one
  via that it costs on a board with no free inner layer seven addresses made way for the bytes
  into the memory's own supply, and cut its plane in two
  (`tests/test_622_byte_layer_in_solve.py`). A held end is freed again where the
  loop finds another net's laid track across its lane on the layer it is
  held on (a firm layer cut: `whole_solve.freed_of_hold`): the group chose
  that layer for the crossings it saw, a track laid across the lane
  there is one it had not, and held at its end as well the lane has nowhere
  to change before it. Another net's copper within the rule of the run bans a layer, and
  two runs within the rule of each other end on different layers. A pair's two
  legs move as one run, and each leg is held off its partner's ball and neck:
  TX_D5_P's run on B.Cu passed under TX_D5_N's ball, moved onto F.Cu it ran
  across it, and the zynq LVDS bus's first 19 nets shipped a short. What
  stands as the field laid it is left out -- the layer a run is laid on, two
  runs laid on one layer -- only where all of the run is laid on that layer:
  a pair's end whose legs stand on two layers is laid on neither (whichever
  the end takes, a leg's run moves) and keeps every ban and every separation
  (`whole_solve.as_laid`, `tests/test_622_split_pair_end_runs.py`).
- **The solve.** A lane's runs between its changes each lie on one layer, two
  lanes cross only on different layers, and a crossing's room is shared only
  by the lanes crossing on one layer.
- **The relayer.** Before the geometry each via end's run is moved onto the
  layer the solve chose for it, and a via left with its net's copper on its
  pad's layer alone is dropped (`relayer.py`). Where the runs moved wall in
  a ball of the arrays on no bus net (`route_bus.walls_made`, the step's
  cage test), every end whose run passes within `WALL_NEAR` (1.6 mm) of that
  ball or of the copper that leaves it -- its escape's stub, its via: what
  walls a ball stands across its way out, not its pad -- stays on the layer
  it was laid on, which walled nothing, and that
  layer is banned for it in the round's re-solves (`VBAN_WALLS`); asked
  again up to `WALL_RETRIES` times (`whole_route.relay_ends`).
  A run moved onto another layer is held there to the clearance itself, at
  KiCad's tolerance, against each pad's true copper (`relayer.clashes`): the
  fanout grid's small slack holds only on the layer the run was laid on. Every
  DRC the step runs grades at KiCad's tolerance too (`whole_route.DRC_TOL`),
  so the step never passes what KiCad's DRC fails
  (`tests/test_622_relayer_moved_run_rule.py`).
- **Layer cuts.** A lane the audit finds against a part on one layer is held
  on another across it -- the first answer, before a side flip. A lane found
  against an array's own pad is held off that layer round the place
  (`ARRAY_CUT_R`): the lanes beside it pushed it there, and another layer has
  room. A drilled ball stands on every layer, so it is no island's cut.
- **Another net's tracks** -- a bus an earlier step routed -- are cut so too: a
  lane found against one is held off every layer the bench's other tracks
  cross that place on, the finding's own among them, and none where they cross
  it on every layer. Held off the one layer, a lane moved a round found the
  next one blocked: sdi_mipi_conv's DDR3 bus runs along U11's south face on
  four of its eight layers, and the loop had stopped there, ENDS CROWDED.
  The cut is FIRM, as a keep-out's: a lane planned across another net's track
  on its layer is a lane not laid. Soft, SDI_D6, already over two vias, broke
  its cut under `~{DDR3_CS}` three rounds running, the same plan each round,
  and the loop stopped NOT CONVERGING with the lane open.
- **A track's cut holds for every lane through its place**
  (`whole_route.place_cuts`): each other lane whose laid path passes within
  the audit's bar of that copper, on a layer the cut holds, is held off those
  layers there too. Held for the one lane found, the next round sent another
  lane through the same crossing: on sdi_mipi_conv the same four SDI lanes
  crossed the DDR3 fan below U11 every round, a different one on B.Cu each
  time, for six rounds. The bus's own stubs are no such place, and a lane
  that ends in the place is not held there: its end is the repair's to move --
  unless that end is a via end (`whole_route._via_ends`), whose run's layer
  the solve chooses. Two lanes' teeth stacked on two layers at one exit, an
  earlier bus's track crossing in front of it on one of them: the lane found
  was held off that layer, the other was put on it the next round, and the
  repair holding every lane it crosses could keep it off nowhere.
- **A lane that only passes an end.** A finding at an array's ends is the
  ends' only where every lane it names ends there, by the one
  test of a lane's end (`ends_findings --own`: the face its end leaves by,
  to that face's reach). A lane to a part's far side found short of its
  pitch with the lane of the near side's last berth is the solve's to move:
  it is held off that layer there, firm, and the loop gives the solve the
  round that asks it. Read off the place alone it was "at the berths": the
  loop stopped, ENDS CROWDED, with nothing asked of the solve, and the
  berth's lane shipped open in four lays of one bus.
- **A twist.** Two lanes found on top of each other, far from both their
  ends, that the round's solve crossed nowhere: the geometry took one across
  the other's approach where its handoff had no room. No crossing of the
  solve's stands there to price, so the history moved nothing and the same
  plan came back. The one whose own end is the farther is held off that
  layer there (`audit_layer_cuts`' `cross`); where the solve did cross the
  two it is its own crossing to price (`tests/test_622_passing_lane.py`).
- **One cut each.** A layer cut is one cut by what the solve makes of it --
  its lane, its island, its layer and its stretch of the lane's route --
  whatever the cut files' rows: two findings of one audit a box apart, the
  lane's stretch the same, were read twice, the second after the first had
  waived the lane's end room, and the solve stopped on sorting the two.
- **Keep-out rule areas.** The audit measures each lane against the board's
  keep-out areas whose tracks are not allowed on its layer
  (`plan_audit.keepout_areas`, resolved as the router resolves them), each
  at the area's own clearance where it has one (`keepout_clearances`: mask
  artwork is no copper and keeps the mask's registration margin, as the
  router stamps it; held to the copper clearance, a lane the router laid in
  its band with no violation was a finding of every audit of a loop that
  then stopped not converging), and a
  lane found in one is held off its layers where its laid path meets the area
  itself, not the area's box (`whole_route.own_spans`, the cut carrying the
  area's shape: the area round U15 is an L whose box reaches U15's berths).
  The router stamps them and the plan did not see them: on sdi_mipi_conv the
  wound SDI lanes round U15 were planned on In2.Cu through the area east of it
  that keeps In1 and In2 clear, and the snap failed them there every round.
  The cut is FIRM (a hundred vias broken, where a layer cut is otherwise
  soft at three): a lane planned through the area is a lane not laid. Soft,
  SDI_D1 on four layers kept its run through the area every round, its
  changes off In2.Cu and back dearer than the break; firm, it held and the
  lane was laid.
- **Cuts on the lane's own route.** A cut is written in route u, and a place
  in u is a line across the frame. Where a lane runs steeply across the trunk,
  a few millimetres of it advance u by a fraction of that, so an island's
  whole box, or a via's whole room, in u lands millimetres from where the
  lane met it. Each cut is held instead to the stretch of the lane's own laid
  route that met what cut it (`whole_route.own_spans`, from the geometry's
  map of each lane's route u to the board, `uxy`).
- **Firm cuts, one solve.** A re-solve holds every cut it can, and breaks one
  only where no plan holds them all, at a hundred vias each (`CUTS_FIRM`): one
  solve, where two layers solve with the cuts hard and again with them soft.
- **The round's repair first.** Before that re-solve, the
  lanes the round's audit and lint name -- with those of its snapped plan
  where that did not pass, and every lane an end of which the relayer kept
  off the solve's layer -- are solved again with every other lane held as the
  plan before laid it: its changes, its layers and its crossings with another
  held lane (`whole_solve` `SOLVE_HOLD`), and only the free lanes' cuts asked
  of it. A lane the audit passes is one whose cuts the smooth plan answered
  (a round whose audit names nothing goes to its passes whatever cuts it
  has), so it is held with them; only a round whose audits name no lane frees
  the lanes its cuts name. Taken when it has a plan breaking no firm cut. A
  lane whose cut it breaks frees the lanes crossing it, and the repair runs
  again, `REPAIR_WIDEN` (3) times at most; with no plan, or still breaking
  one, the whole re-solve follows. Given the whole model each round, a group bus's re-solves (387 to
  456 s each, none proved) moved lanes no finding named, each with findings
  of its own, and the loop stopped not converging on its first round's plan.
  Freeing every lane the round's cuts named, one with a single finding freed
  14, broke the held lanes' cuts and widened to 37 (209 s); freed by its
  audit, it re-solved that one lane in under a second.
- **The whole re-solve, a few lanes at a time.** It starts from the plan before,
  laid out whole, and is improved by the lanes' own search as a fresh solve is
  ([above](#the-solve-whole_solvepy)). With `LANE_LNS=0` it is searched in windows
  (`whole_solve` `SOLVE_WINDOWS`, which the loop sets on that re-solve): eight
  neighbouring lanes in their order along the trunk again with every other lane
  held (`WINDOW_LANES`, `WINDOW_STRIDE`: the next window four lanes on), sweeping
  until a sweep gains nothing, then four batches of the whole model
  (`WINDOW_FULL`).
- **A pair's turn, a grid step wider** (`whole_geo`'s `PAIR_TURN_ROOM`: a
  grid step here, none on two layers). From a pair's end through its end run and
  its two 45-degree turns onto its lane, the lanes beside it on its layer
  stand that much further off. The snap lays that turn on the grid, and at
  the bare bar the single beside it was refitted a few hundredths short there
  every round, round the pairs the snap had laid.
- **Part gates.** A part whose pads stand on one
  face is a gate on that layer. Across the frame at the part, the lanes the
  solve puts on its layer must fit the width left beside it, counted in lane
  pitches: the free width along the whole column, less every such part's box
  grown by its clearance, at the narrowest column across the part's span and
  a via's room either side. A lane over is priced at a hundred vias. Without
  the gates the solve would learn such a wall a round at a time, from the
  geometry's layer cuts.
- **Passages.** Every gap the fixed copper leaves on a layer across a
  column holds its count of lanes at the lane pitch
  (`whole_frame.lane_room`, `whole_passages.passage_rows`), a lane over priced as
  a part gate's. A lane near one of its ends counts in the gap its end stands
  in; any other in whichever gap has room, since what stands between two gaps
  may be passed on either side; and none at a column where its reference stands
  in its own array's box -- the bar round its destination's pads a step before
  its berth, its source's a step past its tooth: there it is arriving or
  leaving, not passing. The fixed copper has the board's
  keep-out areas too -- the rule areas with tracks not allowed and the mask
  artwork, as the router stamps them -- each a piece on its layers: the box
  round a compact area, a sparser one in slabs a lane pitch deep. So the
  solve's rows, the layer walls and the geometry in board xy all go round
  them. The frame geometry holds the same pieces
  (`whole_passages.keepout_pieces`) as islands of its static copper, each at
  the area's own clearance. Without them its layout stood up to a millimetre
  inside a logo in front of an array's face, and the geometry in board xy
  began from lanes it had to read out of the area one by one
  (`tests/test_622_keepout_known.py`).
- **Passive regions** (`whole_solve`'s `REGION_W`, 2 vias, and
  `REGION_REACH`, 3 lane pitches). Parts whose pads stand on some
  routing layers only -- decoupling caps, an RF network's 0402s -- within a
  lane pitch of each other on a layer they share make a region. A lane whose
  reference route (the frame's, as the geometry draws it) passes within the
  reach of one is priced two vias on each of the region's layers it is on
  there, so the solve puts it on another layer where one is free; and the
  lanes it still holds on one of them take at most half the room that layer
  has open across the region (on a line square to the lanes' way through it,
  the region grown by the reach, less the layer's islands and the arrays), a
  hundred vias past that. A lane's bit on a region's layer only prices and
  caps, so it is set one way, wherever one of its sample points' runs is on
  that layer (the points' bits shared by the region's layers); the plan
  reports the lanes its own runs put there. On the LVDS bus's first 32 nets
  the plan ran lanes on F.Cu in the 1.2 mm between U5's south face and its
  row of caps, a dive 0.33 mm off C151; with the regions the first fanout
  round lays every lane (69 vias), where three rounds had left a net open.
  A keep-out area that stands on some routing layers only is an island of
  such a region too, in the pieces a lane goes round
  (`whole_ctx.passive_regions`).
- **A pair's dive, in millimetres along its lane.** Whether a pair's dive is
  at its end, and how long its straight run is, the geometry counts along the
  lane's laid copper, not in the frame's columns. A lane running down a
  channel the spine crosses covers several millimetres a column; counted in
  columns, a pair millimetres down the channel was still at its tooth, held
  at its tooth's offset through its dive, and crowded the lanes beside it.

### Each machine, the same answer

**The standard:** a board routes on every machine or on none, no solve hangs, and
a machine gives the same copper on every run, whatever Python's hash seed. Two
machine types may route a board to different copper -- their C libraries round
differently in the last bit, and CP-SAT keeps a different plan among equal
optima -- which is accepted; a board that routes on one and not the other is
not.

| what could move a machine's answer | what holds it |
|---|---|
| an LP with a face of optima | `lp_tie_break` and `lp_round` on both LPs (`detmath.py`): a fixed cost per column below any real cost's step, and the solver's last bits rounded off |
| the order of a set or a dict under a hash seed | sorted wherever the order reaches a model |
| a clock budget | none: every budget is in work |

Nothing swaps the platform's math functions: the steps of a run share one
process under `--inproc`, and `autoroute.py` reads the step's modules in its
own. `tests/test_622_detmath.py` holds the LP helpers to one answer per model
and every awx module to no such swap. To check a change keeps a machine's
answer, route a few generated buses twice under two hash seeds and compare the
two runs:

```bash
PYTHONHASHSEED=1 python3 synth_handoff.py --only s4,n4 --outdir A     # --list prints the cases
PYTHONHASHSEED=2 python3 synth_handoff.py --only s4,n4 --outdir B
python3 synth_ab.py A B                                               # 2 cases in both, 0 differ
```

---

## The braid's pieces

The earlier router was a corridor braid: the lanes routed in corridors of
two pages, every lane by the production grid router inside its band. The
whole route plans every lane before anything is routed, and what it takes
from the braid stays in `braid.py`: the bench's reading (`setup`: the ends,
the layers, the taut paths), the obstacles, and the routers that lay one
lane or one pair in its band (`Corridor.route_lane`, `route_pair_lane`,
through `route_lanes.py --plan`).

`synth_bus.py` writes synthetic buses with a known optimum
(`synth_bus.py --self-test` checks its truth model).

---

## Shared pieces

### Vias in pads

Every write that can put a via in a pad declares IPC-4761
Type VII on it (`ship_vias.stamp`), as the route step does (#962).

### One source for every routing number (`rules.py`)

`awx/rules.py` is the single definition of the chain's design constants:
every module's constant defaults to it, and every stage installs from it
(`rules.install_defaults()` in each entry point). It does not resolve numbers
from the board: `py_router` does that, and the chain is given its geometry
(`Rules.from_router_config(cfg)` is the seam).

`route_bus.py` supplies it, taking the chain's sizes as the routing CLIs take
them: `--clearance`, `--clearance-ceiling`, `--track-width`, `--via-size`,
`--via-drill`, the hole-to-hole and edge floors, and `--fanout-track-width`
for the escapes. One omitted is resolved as `route.py` resolves its own: the
board's Default net class, else the fallback; the clearance capped at a
ceiling; the floors the board's own; every size pinned up to the fab floor.
With `--escalation board` and no `--clearance-ceiling` the step keeps the board's
own rules as `route.py` does (`keeps_board_rules`, docs/configuration.md): every
size is raised to them; the rings of its vias, on every rung, are as wide as Board
Setup's copper-to-hole distance asks beyond the one clearance the step spaces by
(`hole_ring`: KiCad measures from the hole); and the board ships with the project it
came with (`own_project`) where the step otherwise lowers it to its copper
(`shipped_rules`).
The rules go to every stage as one setting (`rules.SETTING`), and `rules.install()`
rewrites a module already imported, bit for bit as the import would
(`tests/test_622_rules_supplied.py`).

**A rule region raises a group's sizes** (`route_bus.region_sizes`). A
`.kicad_dru` clearance or `track_width` rule scoped by a rule area or by a
part's courtyard is held by position in the route step
(`py_router/area_clearance.py`). The bus step lays a group at one lane
track, one escape track and one clearance, so it takes such a region as a
fan-out does (`area_clearance.part_region_floors`), tighten only: where a
part of the group -- its source or a destination -- has its pads in a region,
the group's tracks are raised to the region's `track_width` minimum and its
clearance to the region's, over a `--clearance-ceiling` too (a rule outranks
the ceiling). Every stage of the group resolves the sizes it is given, so its
ends, its field, its lanes, its router buses' `route.py` and its ties are
drawn and spaced at them; a bus's own process is given them as the flags it
already takes. The minimum also rides in the rules (`Rules.track_floor`), and
nothing narrows a track below it of its own accord: no rung of the group's
escalation, no necked end stretch of a lane (`braid.route_lane_necked`), no
finer via of the field -- the vias step down as they do. The teeth of a served array's pairs are drawn at the
region's minimum and stood at its clearance at an array that stands in one
(`served_pairs.region_teeth`), as the pair step builds a pair that passes
such a region. There is no flag: the rules file is the one source, a board
without one is not read, and a group whose parts stand in no region is
routed at the sizes asked for, its rungs as they were
(`tests/test_dru_region_bus_sizes.py`).

**A rule that binds the group's nets raises its sizes too, wherever they
stand** (`route_bus.net_rules`, read in `region_sizes`). The board's rules
file is read by `py_router`'s own resolver (`design_rules.DesignRules`, KiCad's
precedence), and only a custom rule's value counts -- a net class and a Board
Setup minimum stay the chain's sizes' to say. Tighten only, the whole group at
the largest value a rule asks of it: the lanes' and escapes' tracks raised to
the largest `track_width` minimum a rule sets the group's bus nets on any
copper layer, the clearance to the largest a rule sets between two of them
(over a `--clearance-ceiling`), the via and its drill to what the via rules
ask of a via of a net on the group's parts (`DesignRules.via_meeting_rules`),
the edge clearance and the holes' spacing to a rule's where it asks more. The
minimums ride in the rules (`Rules.track_floor`, `via_floor`, `drill_floor`,
`ring_floor`), and no rung of the group's escalation, no via in a pad and no
array's escape a rung down steps below them (`rules.rung_floors`, which raises
every rung of `fab_tiers.escalation_rungs` to them under every policy). Each
track a stage draws for another net -- a supply ball's stub, a strap, a tie,
another net's way out of the array, a pair's tooth -- is drawn at the width the
rules bind ITS net to on its layer (`route_bus.rule_widths`:
`DesignRules.clamp_track_width`, the route step's reading of an explicit
width). What the group's one clearance and its sizes cannot hold is named in
the log and in the step's summary (`rules_not_obeyed`): a clearance a rule
asks between some of its copper and other copper above that one clearance, a
kind the step does not hold (a via count, a track angle, a length or skew
window, a hole clearance), a `disallow` of a track or a through via, a
condition the resolver cannot read. Of a length or skew rule the step says
more, on the board it hands on: how long each net of the rule's group is,
where the rule wants it and what it lacks or has too much, as `check_drc`
grades them (`route_bus.lengths_said`, `check_drc.length_groups`, the
summary's `length_groups`). A board with no rules file is not read at
all (`region_sizes` returns the very sizes before it parses anything, and
`rule_widths` the very tracks), so it is routed exactly as before
(`tests/test_622_bus_board_rules.py`).

**A net that is no lane keeps its net class** (`board_rules.hold_classes`). A chip
at the end of a bus has other pins beside the lanes', and a supply's or a gate
drive's may stand in a class that asks more than the step's one clearance. Its
pads then ask it as their own clearance, on the board as every stage reads it, so
that lanes, vias and the ways of other pins stay that far off. The search of the
ends still lays its own way out at the one clearance; what of the field stands
nearer than a class asks, by the check the step is graded by, goes off it again
before a lane is laid (`lattice_group.held_off`), never a lane's, a pair's led out
before them or a poured net's. Its pin is left to the fan-out of its part and the
route step, which hold each net at its class
(`tests/test_622_net_class_of_other_nets.py`).

**A rule that asks two KINDS of nets apart is held pair by pair**
(`pair_rules.py`). A rules file may keep one net class's tracks a larger
distance off the other classes' tracks; the group's one clearance at that
distance spaced every lane of the group at it, about 2.8 times the room.
The step reads, by py_router's own resolver, a PAIR TABLE (`pair_rules.table`):
the clearance between a track or via of one kind and one of another, the
kinds the classes of nets no clearance rule tells apart, each entry the larger
of the step's clearance and the custom rule's value. None where no pair is
asked more -- every board whose rules bind no pair differently runs as before,
its rules setting the same string. The group's one clearance is then the
largest a rule sets between two bus nets of ONE kind (`net_rules`'
`pairs`), and the table rides in the run's rules to every stage
(`Rules.pairs`, `pair_rules.pair_view`): the geometry's pitch rows
(`whole_geo`, `whole_embed`, `whole_polish`) stand two neighbouring lanes of
two kinds the rule's extra farther apart past their ends' terminal zones,
the snap keeps a placed lane and a static track of another kind that much
farther off a lane's track cells (`whole_snap`), the coupled solve between
buses couples two kinds' lanes within the rule's reach (`whole_joint`), and
the crossing solve takes the extra off a gap's room once for each change of
kind in the bus's order wherever lanes of two kinds pass it together
(`whole_solve`'s part gates: the conservative form). Each of these holds the
pair outside the ball fields' boxes only (`pair_rules.field_boxes`).

At a row part the two kinds meet at the ends. The search of the ends reads no
pair table yet: it holds every two ends at the run's own clearance, and what a
rule asks more between two kinds there is the lanes' stages' and the grade's
to find.

**Inside a ball field, the board's own exemption** (`pair_rules.escape_plan`,
`stamp_text`). Two neighbouring balls' escapes cannot stand a larger
clearance apart at a fine pitch. Where the board's rules lift it for tracks
that are members of a named KiCad group (`memberOfGroup()`; the name read off
the rules file, never written in code, a pattern not used and named), the
step makes its PACKAGE ESCAPES members of that group: every track of a net
with a pad on a ball array lying in the array's escape box -- its balls' box
grown by one pitch (the extent of its lattice) and by the run two neighbouring
lanes at the step's clearance need to step apart, at 45 degrees, to the
largest clearance the group lifts -- a track with one end inside split at the
box's edge, its inner piece the member. One group block, in the board file's
own dialect, a uuid derived from the group's name, rewritten from scratch
before every check of the step reads the board and on the board it hands on
(`route_bus.escape_stamp`); an item already in another group is left there;
the members counted in the step's summary (`escape_group`: the group, its
rule, the tracks, the pieces split at an edge, per array). The gate is
check_drc, which grades a grouped track with its groups as KiCad does
(py_router's `PCBData.copper_groups`), so a lane that has not stepped apart
by the box's edge is a violation and refused, never exempted further. Where
no group lifts such a rule, the field is laid at the one clearance and the
rule is named, by its name, as not obeyed there (`pair_rules.field_unheld`)
(`tests/test_622_bus_pair_clearance.py`).

With nothing supplied, as on the benches:

| quantity | source | value |
|---|---|---|
| spec clearance | `rules.SPEC_CLEARANCE` -> `topo_strings.SPEC_CLEAR` | 0.1 (fanout, grade, the project written) |
| braid hug clearance | `Rules.hug` -> `braid.CLEAR` | 0.105 = clearance + 5 um |
| lane track / fanout track | `rules.TRACK` / `Rules.fan_track` | 0.127 / 0.1 -- two widths on purpose |
| via size / drill | `rules.VIA_SIZE` / `VIA_DRILL` | 0.25 / 0.15 |
| lane slice, lane pitch, exit pitch | `Rules.lane_slice` / `.lane_pitch` / `.exit_pitch` | 0.232, 0.35, 0.38 at the chain's own lane; the two pitches scaled as a run's slice (`rules.pitches`) |
| hole-to-hole / edge | `Rules.hole_to_hole` / `.edge_clearance` | read off the board, tighten-only |

### Measuring honestly

- **A board with open nets has artificially low vias.** Only 0-open boards
  compare.
- **A single board is not a result.** Judge on the recorded boards and the
  generated buses; run-to-run spread on one board is 2-3 vias.
- **Quote the settings with the number.**
- **A board that routes on one machine and not on another is a defect**, and
  so is a run that does not repeat itself on its own machine. Find the stage
  that does not repeat by comparing two runs' stage outputs in the order the
  chain writes them.
- **There are no clocks.** Every budget is in work; a clock budget makes a
  slower machine answer differently, not later.
- **Verify every new flag byte-identical with the flag off.**
- **Grade at the routed floor with the right checker**, and check a "clean"
  board's connectivity separately from its DRC.
- **The profiler inflates hot Python rows three to five times.** Time
  without it before deciding what to port or cache.
- **Look at the renders.** `../py_router/route_render.py`; the copper is the
  plan.

### The tools

**The whole route:**

| | |
|---|---|
| `route_bus.py` | the bus step: a board as the chain hands it on, its buses routed in the board's own frame, graded on the board (`BUS ..`), handed on whenever their own nets come out clean, another net's copper it laid put back first (`tests/test_622_bus_handed_on.py`); the buses it routes and the parts it leaves, each with why (`bus_plan`, `find_buses`, `--find`: `tests/test_622_find_buses.py`), each source's buses one group (`route_buses`), the lanes on every copper layer (`all_layers`); the lanes handed on locked (`lock_lanes`: `tests/test_622_bus_lock.py`); a pull pad a short tie reaches joined to its lane on the routed board (`attach_pulls`: `tests/test_622_attach_pulls.py`); a net a pull or a termination alone keeps out laid as a lane (`pulled_nets`: `tests/test_622_route_bus_pulled.py`); one source and several ends as one whole route, `--bus SRC:U4+U3` (the parts one destination, `whole_frame.Group`: `tests/test_622_two_end.py`); `--src`/`--dest`, one bus by itself with its own ends, a group's per-bus process; a supply pad's way a via site, not its view's edge (`_ways_closed`), the lay's remedies refusing to leave one none (`walls_made`: `tests/test_622_supply_way_lanes.py`), one still left so named (`walled_grade`'s `no_way`) |
| `negotiated_buses.py`, `whole_joint.py`, `joint_lanes.py` | each source's buses one group (`route_grouped`): every bus captured, the group's ends, every bus on the shared field in its own frame and a process of its own (`route_on_field`), merged (`merge`, `conflicts`, `give_back`, `protect_laid`); the buses' first plans and every loop's re-solves one coupled solve, one CP-SAT model, the buses in step, coupled where two buses' lanes cross or come within a lane's pitch (`whole_joint.py`, `JOINT_DIR`, `whole_route.joint_loop_sync`); each bus's lanes published in the board's frame and laid as copper of their own nets on every other bus's stages (`joint_lanes.publish`, `foreign`) |
| `group_ends.py` | the group's ends step (`negotiated_buses.route_grouped`): the board prepared, the ends and the field by the search on the lattices, whom the field walls in and its lessons (`field_walls`, `ways_on`, `shut_by_escapes`, `island_cuts`); what a bus's own step reads of it (`bus_nets`, `every_net`, `layers_free`) |
| `lattice_array.py`, `lattice_ends.py`, `lattice_group.py`, `lattice_capture.py`, `part_rows.py` | the parts of a group as lattices measured as the board is graded, the field drawn from what the search chose, read back and asked which pads it walls in; a bus's capture built on its base board with no fanout ([above](#the-ends-on-the-lattice-in-one-search)). |
| `one_search.py`, `one_sides.py`, `one_parties.py`, `one_pairs.py`, `one_buses.py`, `one_leaving.py`, `one_matched.py`, `one_layer.py`, `pad_agents.py`, `lane_ways.py`, `round_room.py`, `change_places.py`, `pair_legs.py`, `held.py`, `compiled.py` | the group's ends: one queue of every lane, pair, ball, pin and pad ([above](#the-ends-on-the-lattice-in-one-search)). `one_leaving.py`: the two balls of a pair no bus carries leave their array side by side; `one_matched.py`: what a lane that goes far round owes the group that is drawn out to it; `one_layer.py`: what a track of a byte costs that is not on its byte's layer; `pair_legs.py`: a pair's legs as far apart as they ask, and at the end as wide as their net class draws them; `held.py`: a table bounded in bytes; `compiled.py`: what of it is compiled ([the list](../rust_router/README.md#the-bus-steps-search-for-a-groups-ends)) |
| `field_ties.py` | a ball joined to its pad beneath its array before the arrays are fanned out (`lay_beneath`); the field's ties: the pads on a poured net beneath a group's parts and beside them (`beside`: `tests/test_622_field_ties_beside.py`) tied on the fanned-out field, before the lanes (`group_ends`, after the field is measured), and after them the pads a pour alone joins and the packs' rail pads and stubs (`lay_after`, `clear_of`, `relay`: `tests/test_622_supply_ties_packs.py`) |
| `way_out.py` | whether a pad has a way out of the view round it, to another pad of its net or into a fill, looked for point by point between what stands (`rust_router/src/way_out.rs`): asked first wherever the walled grade (`route_bus._caged_on`) or a supply load (`route_bus.supply_cuts`) would ask its rasters, which are asked of the few pads left (`tests/test_622_way_out.py`) |
| `pocket_ways.py` | a pocket's ways out counted against the pads that need them, at the sizes the chain routes at (`full`, `ask`): each part's bare pads asked by themselves, the parts whose ways cannot stand together one pocket asked whole (`together`), a part over-full by itself a pocket by itself, the pads of one number one claimant; and what an over-full pocket holds tied: the poured nets' pads inside it (`tie`), the other pads' way out laid (`way_out`) -- `route_bus._pocket_ties`, after the supply ties; a pocket the lanes made that is still over-full teaches the next lay its poured pads, tied before the lanes (`field_ties.lay_rails`) of the group laid again at the same sizes and kept where it grades strictly better (`route_bus._lay_taught`) (`tests/test_622_pocket_ways.py`, `tests/test_622_pocket_room.py`) |
| `bus_ends.py`, `end_front.py` | a group's ends handed to a bus's own route: its field and plan, their audit, the board set aside when they are refused (`tests/test_622_refused_keeps_project.py`); what stands in front of an exit (`tests/test_622_exit_front.py`) |
| `escape_moves.py`, `escape_plan.py` | a part read as a grid -- a ball array, pins in rows (`row_part`), a row of small parts' pads -- and the escapes one pad or ball has (`enumerate_moves`), from which a crowded ball is let out again; every test of a ball's coordinate against a line of its array within one tolerance, `ON_LINE` (`tests/test_622_grid_tolerance.py`, `tests/test_622_row_part.py`); the copper an escape is measured against (`Copper`: `tests/test_622_escape_copper.py`) |
| `whole_route.py` | a bus's whole route on the ends it is given (`chain`): the solve, the loop, the lay, its repairs, the last resort -- graded in one line (`WHOLE K=..`); the loop's layer cuts from the audit and the snap (`tests/test_622_layer_cuts.py`); a lane the field gave no end left out, open (`with_ends`: `tests/test_622_whole_route_no_ends.py`) |
| `modal_whole.py` | one command run in the cloud on this machine's files at their own paths (`stage`) |
| `cp_seed.py` | the bus step's seed: every CP-SAT solve under one (`BUS_SEED`, else CP-SAT's default) -- the same board and seed the same plan; a deterministic hinted search of several workers stopped at a proof made while loading the model, where CP-SAT 9.15 aborts the process (it answers INFEASIBLE; `tests/test_622_cp_seed_loading_stop.py`); `solve_apart`, a solve in a process of its own |
| `whole_frame.py` | the frame of a bench (a part on a ring's stack: `tests/test_622_ring_room.py`; a row part's ring cut by room first: `tests/test_622_row_cut_room.py`; the source's far face: `tests/test_622_far_face_teeth.py`) |
| `ends_findings.py`, `ends_near.py` | what a loop's findings say of a run's ends, by one test (`tests/test_622_ends_near.py`, `tests/test_622_passing_lane.py`) |
| `pair_router.py` | a pair the lanes left open laid as a pair by the chain's pair router, before route.py takes the nets left open one at a time (`route_bus._router_step`) |
| `ends_nudge.py`, `ends_reescape.py`, `ends_passive.py`, `ends_padvia.py` | a crowded end repaired on the round's bench (`whole_route.repair_ends`): a lane's via or tooth, or another net's via, nudged the smallest step clear of a finding; a ball escaped again, its first stretch clear of every other net's copper, laid alone by `source_realize.realize`; a small part moved a short way off the lane; a via in the pad of a row part's pin, where the solve found no plan with the berths it had |
| `whole_solve.py`, `whole_geo.py`, `whole_polish.py`, `whole_snap.py` | the crossing and layer solve (a pair's layer cut on two layers, held as a single's, and a cut in a lane's end room read at the changes the plan lays: `tests/test_622_pair_layer_cut.py`), the geometry LP (a part seen from several frames: `tests/test_622_part_frames.py`; islands made of pads: `tests/test_622_pad_islands.py`), the polish, the snap onto the router's grid |
| `whole_cells.py`, `whole_passages.py` | each layer's free space cut into its pieces, and the layer walls they give a bus's lanes before any plan; the fixed copper a bus's lanes go round, the one list the walls and the embedding read (a group's part standing only on its pads' layers), and the passages it leaves the lanes layer by layer, which the solve counts |
| `lane_lns.py` | the lanes' own neighbourhood search: a plan of the solve, or of the buses' coupled solve, improved by small models of a few lanes each, the others held (`tests/test_622_lane_lns_masks.py`) |
| `kept_ways.py` | the ways out of the balls a plan walls in, laid on a copy of its bench for the loop to plan round (`tests/test_622_kept_ways.py`) |
| `whole_embed.py` | the geometry in board xy, a stage of its own: a geometry of a solve fitted again in each layer's free space, the vias free; drawn with its cells and each lane's own points (`--draw`, `--draw-cells`, `--draw-points`); in every loop round |
| `whole_audit.py`, `whole_gate.py`, `whole_lint.py`, `whole_render.py`, `whole_ctx.py` | a plan installed and audited, gated, linted, drawn; the bench they share |
| `route_layers.py`, `relayer.py` | the routing layers (`ROUTE_LAYERS`), which of them carry planes; a via end's run moved onto the layer the solve chose, its via dropped where it is left on its pad's layer |
| `pack_lanes.py` | the pack stage (`route_bus.py --pack`, the setting `BUS_PACK=1`; off by default): a round's laid single-net lanes packed on a board of its own, which the chain keeps only where it grades no worse than the lay and walls in no pad the lay left a way out (`whole_route.chain`'s `pack_lay`, `pack_walls`); a pair, a necked lane, a lane whose copper is no one chain from its tooth to its berth, and a lane the caller holds (`--hold`: one the pack moved by a pad it walled in) left as laid, each named |
| `pack.py` | the packer: the lanes taken in their order across the bus, each relaxed as a taut string between its two ends, which never move -- a point on a layer against that layer's copper, a via against every routing layer's -- emitted as octilinear copper and validated piece by piece at the true radii; a lane whose packed copper fails keeps the router's. Opt-in, the setting `PACK_JUMP=1`: THE JUMP'S PACK -- the lanes packed from the bus's centre line out, each run laid on the least-measure way through the free room beside the bus's copper packed inside it, over or round an obstacle (`jump_string`), a move kept only where it lowers the pack's measure (length + `PACK_PULL`, default 0.5, x the run's distance from that copper up to `PACK_REACH`, default 1 mm), the whole pack again until no lane moves (`pack_until_still`); `PACK_STACK=1` takes that copper on every layer, a run drawn under or over the bus on the others too; `PACK_CENTRE=order` packs by the bus's order instead of its centre line |
| `synth_layers.py` | the bus step on generated buses on two to six routing layers, each graded against its optimum on that many layers (`synth_bus.truth_layers`, `truth_wind`) and drawn layer by layer, `--sheet` every case on one image |
| `synth_handoff.py` | the bus step on generated buses (`synth_bus.py --ring-n/--ring-s`, parts anywhere round the bus with `--part KIND@ANCHOR:U:V`, turned with `:rDEG`): ring faces, parts beside the facing column and in the ring's path on either layer, parts in front of every kind of stub, walls, the bus arriving at an angle, crossings, pairs -- each graded on the board and on the handoff (every join drawn, no lane stepping back, nothing paid holding a trunk end) |
| `resolve_round.py` | a round's first solve again on its own board |
| `replay_stage.py`, `replay_loop.py`, `replay_round.py` | a bus's recorded run again in pieces, nothing before them run: ONE stage of a round under the environment its loop gave it (a snap from the loop's plan, a repair re-solve from its hold and cut files -- seconds; `replay_stage.round_env`), the round's LOOP from a given plan with a later round's cuts, history and flips, and the round on its recorded ENDS |
| `frame_render.py`, `snap_render.py` | a round drawn with its frame -- trunk, arrival, rings and their handoffs, a group's front -- and a plan's lanes; a snap's laid lanes at track level: a pair's two legs by layer, its dive and crossover barrels as the router stands them, the lanes not laid crossed out |
| `synth_ab.py` | two runs of the generated cases compared case by case (`tests/test_622_synth_ab.py`) |
| `whole_movie.py`, `whole_movie_sound.py` | a film of one run on any number of layers, five minutes at most (colour for layers only: each copper layer its colour, apart by lightness as well as hue, a via a ring split in its two layers, every other meaning in greys and shapes; a legend of the board's stack-up), the ends to the copper: a cold open on the laid copper; for a bus step's run on its group's field, the group's ends (its buses, the lattices, its search run again from its recorded inputs and watched -- every state on the way to the one laid, compared with the run's by `--check` and kept as `trace_ends.json` -- and the field as laid), then one bus end to end -- its round's solve and geometry (the 2-D geometry too, where the loop ran it) run again under observation and filmed only where each writes what the chain wrote (`--check`: that comparison alone; a negotiated bus's first solve compared with its `solve.solo.json`, the coupled solve's plan then a scene of its own, and the negotiation from the step's records: every bus on one clock, the coupled solve's couplings, every bus laying its copper, all together on the merged board) -- the lay, its loop told plainly, the negotiation and every bus together, what the step lays last on the merged board (its router's nets, the ties, the starts of pairs no bus routes, the pairs' widths), and a closing on the board it hands on; of a group it follows the featured bus, whichever bus's run is named, each bus called as in the step's log (`U2-U3` from chip to chip) and another bus's lane of a line they share drawn as the copper in the way it is; `--sound` adds a sound track (`whole_movie_sound.py`): every scene narrated from the run's own numbers, effects on what the scenes draw and music, mixed by ffmpeg, the film's timeline fitted to the narration -- spoken by default in the neural Kokoro-82M voice `kokoro:am_puck` (installed into `~/.cache/krt_tts` and its weights fetched there on first use only; `whole_movie_sound.py --fetch` ahead of time), or `--voice NAME` a macOS `say` voice; without `--sound` the film is unchanged; `--short` cuts the run instead into a 30 s short of a few of its moments (a hook on the laid copper, the group's search, the taut strings, the solve's plans on the strings, the 2-D geometry's rounds, the snap, the lay last), each an excerpt of the film at one framing of the bus, chosen from the run's own records, cut on the pulse of the film's own music, with its effects at -14 LUFS and no words, captions or cards |
| `plane_render.py` | a board drawn with its planes: each zone as KiCad fills it (its outline without KiCad's python), each (net, layer) its own colour at alpha, outlined thin black; the buses' tracks (route_bus summaries, or every net's) by layer over them, the arrays boxed, the page turned by quarter turns (`tests/test_622_plane_render.py`) |
| `baseline_render.py` | boards of one bus drawn alike in a grid, to compare them by eye: the bus's nets by layer, every other net's copper grey |
| `stage_cache.py`, `stage_memo.py`, `lp_memo.py`, `lp_lazy.py`, `awx_settings.py`, `detmath.py` | the stage cache on disk, a harness's; a stage and an LP asked again in one process answered from memory; the geometry's LP solved on the rows that come to bind; the settings every module reads by name; one answer per LP |
| `qfn_lattice.py`, `lattice_qfn.py`, `lattice_plan.py` | a row part's lattice by itself: the tool, the lanes laid on it, the plan of their order and layers ([above](#a-row-parts-lattice-qfn_latticepy-opt-in)) |
| `served_pairs.py` | the ways out of the served arrays' differential pairs no bus routes: led out before the buses, or given a tooth after them ([above](#the-bus-step-on-a-real-board)) |
| `chain_after_bus.py`, `chain_fanouts.py` | the rest of autoroute's chain on a board the step handed on; its plan and fanouts alone, which the step asks before it keeps a tie |
| `run_trace.py` | what a run saves, for a person to read: the code that ran and its settings (`run.json`) |
| `step_processes.py` | the step's processes end together: the step told to end takes its stages with it, and a stage whose parent is gone ends by itself at its next word (`tests/test_622_step_ends_its_stages.py`) |
| `bus_events.py` | the bus step's progress events: one JSON object a line in `<OUT stem>.bus/events.jsonl` (`BUS_EVENTS`), written by every process of the step as it goes and read by the GUI's Bus tab -- never by the routing (`tests/test_bus_events.py`; the stages and payloads: `docs/bus-routing.md`, "Progress events") |

**Shared pieces:**

| | |
|---|---|
| `fanout_from_plan.py` | a bus's nets, balls and ends off a board (`ends_of`), a crowded ball's escapes (`source_menu`), the ties under an array's balls (`tie_vias_under`), a board's project carried with it (`copy_pro`) |
| `source_realize.py` | a ball's asked escape laid by the production fan-out engine and audited |
| `connect.py`, `corridor.py`, `topo_strings.py`, `taut_fast.py` | the real router, corridors (a lane's layers on its two pieces: `tests/test_622_piece_u.py`; a ring wound round the destination from a bundle arriving at a slant: `tests/test_622_wrap_spine_slant.py`), the taut relaxation |
| `pairs.py` | a differential pair's rules: its hand, end connectors, dive room, crossover, staircase |
| `end_poses.py` | the best poses a pair's end connector may stand on, for its lay: only those drawn that can be among them, by the least each one's legs can measure (`tests/test_622_end_poses.py`) |
| `plan_audit.py`, `route_lanes.py` | a plan's checks before routing (run by `whole_audit.py`); a plan's lanes routed one at a time in band (`--plan`), with renders and a refused search's frontiers |
| `ship_vias.py`, `rules.py` | Type VII on a via in a pad; the routing numbers |
| `board_rules.py`, `copper_gates.py`, `pair_rules.py`, `pours.py` | the board's own rules as the router applies them (a hole with no copper, a pad's own clearance, cut-outs, the edge); what a track or a via a stage lays itself keeps off (the outline, keep-out areas, filled copper); a clearance rule between two kinds of nets, held pair by pair; every pour of the board named once, and those the step cut (the summary's `pours_cut`: a cost, no part of the verdict) |
| `detect_buses.py`, `taut_clean.py` | the taut string of each net of a bus; a relaxed string checked clear of copper |
| `past_tracks.py` | the lines of the lanes that lie across another bus's tracks, drawn past them (`tests/test_622_past_tracks.py`) |

**The braid's pieces:** `braid.py`.

**Benches, frames and comparisons:**

| | |
|---|---|
| `coherent_nets.py` | a bus's nets by name, and its ladder |
| `flow_frame.py`, `make_bench.py` | the canonical frame; the nets between two parts, a board file's tracks and vias read and taken off by their text |
| `synth_bus.py` | the synthetic channel with a known optimum (on two to six layers: `truth_layers`; with lanes free to go round the destination either way: `truth_wind`, with `--ring-e` berths on its far face (a block `--e-depth` columns deep), `--pattern rotate`, and `--closed` arrays no lane can pass under) |

### What came into `py_router` with it

- **The under-pad engine** (`bga_fanout/underpad.py`):
  - the **joint escape** (`joint=True`; no step asks for it any more):
    a whole array's planned moves --
    escapes, straps, plane drops -- laid together, stepped down the fab
    ladder only while a ball is left. A plane drop planned at a gap where
    its net's via already stands lays its stub alone, one planned off the
    array's edge is laid there, one planned with a finer rung's via is laid
    at that size, and a plane ball's planned strap is laid to a neighbour
    that dropped;
  - a stub is checked against other nets' tracks **on its own layer only**
    (`stub_track_conflict`; its via against every via as before), for every
    caller;
  - a ball's centre via judged at the pad centre, where it is laid;
  - the shrink, surface and rip-swap rescues work per ball, counting the
    board's copper as well as the call's.
- **`bga_fanout`'s two-pass fanout (#129):** a net that already carries
  copper is left alone; the two passes are compared counted the same way
  (nets with no escaped ball, then bare balls); the second pass runs the
  under-pad engine, which routes around the first pass's copper; a failed
  plane drop is retried at the fab-floor rung. `flip_frame` mirrors a joint
  plan's straps.
- **Planes poured before the fanouts** (`route_planes.py`,
  `plane_lattice.py`): the pour's clearance lowered to what threads each
  array it serves (never below the fab floor), and the fanout's via stepped
  down when a pour still cannot pass between its vias, disclosed in
  `design_rules`; every deferred pad seeds its split; a split's islands
  joined by corridors that clear every other net's region.
- **`GridRouteConfig.diff_pair_setback_floor`** (default `None`, the old
  floor): the least setback the pair router takes from a terminal. The whole
  route's pair step sets it to 0, so the router takes over at the plan's own
  poses. A config field only: no CLI flag or GUI control reaches it.

---

## TODO

Ordered, highest value first. An item leaves this list when it is done or
abandoned with a measurement. Untried ideas live here and nowhere else.

### First, the bus step from the start by default

The step is in the production chains: `autoroute.py` (where its chain leaves a net
open, or from the start with `--bus-step`), the `/plan-pcb-routing` skill's Step 1a,
the Bus tab. It does not run from the start by default
(`routing_defaults.BUS_STEP`). Left before it does:

1. **The gate.** The full chain with and without the step on the recorded boards
   that have a bus: open nets and real DRC not worse, the bus's vias down, paired
   and directional on three boards or more.
2. **The outline as it is drawn.** The solve, the layer walls and the geometry
   keep the lanes inside the board's bounding box
   (`whole_passages.window`); only the ends' search, the polish and the router
   read the outline itself.
3. **Net classes pair by pair.** A group is laid at one clearance, the widest a
   net class of its lanes asks (`autoroute.lanes_ask`), where KiCad asks each two
   nets for theirs: the search of the ends has one table of distances for every
   lane.
4. **Multi-drop nets.** Of a net with pads on other parts only the run between
   the bus's two parts is a lane, each other pad a stub left to the chain
   (`pulled_nets`), and a net with more than one pad on either part is no lane.
   Lines that three ball arrays share go on
   [from chip to chip](#lines-that-go-on-from-chip-to-chip). To try: the same
   to a row part, and for fewer than 8 nets.
5. **Stages as functions.** Each stage is a script driven by its arguments and
   the settings, and importing `whole_ctx` changes the working directory.

**The lanes:**

- **A via's room in the solve's passages.** The passage rows
  (`whole_passages.passage_rows`) hold each gap of the fixed copper to its count of
  lanes at the lane pitch. They count neither the bus's own vias among that
  copper nor a change of layer the solve plans inside a gap, whose via needs
  its room there on every layer. The geometry now takes a lane round the
  copper where a passage is over full and another way has room; where none
  has, the plan is still the solve's to change. The idea: columns that
  measure a via's room (the real pads and the bus's own stubs and vias, not
  the arrays' grown boxes), the bus's own vias among the fixed copper, and
  each planned change counted at a via's width in every layer's row of the
  gap it stands in.

**Later:**

- **Length and time matching inside the step:** group spreads and pair skews
  in the judge, room for meanders in the geometry, the production matching
  on the step's own copper. The room as the geometry's own: each lane's
  meander area a variable of the LP, with the groups' length targets among
  its constraints, and a target it cannot meet sent to the solve as a cut,
  as the rules it must pay for are. This is the two-stage matching of
  Fang et al. (DAC 2024) and Lin, Guo and Fang (TODAES 2026) -- a region of
  its own for each trace by LP, then meanders within it -- with the regions
  planned with the lanes rather than cut from a finished route.
- **The farther memory in the ends' price.** At a chip that most of a group's
  lines come to by the chip before it, the price on
  [lanes that will be drawn out](#the-ends-on-the-lattice-in-one-search)
  (`one_matched.py`) holds against each other only the lanes that go there
  straight. To try, where the last step leaves such a group out of its limits: a
  line's length there begins where the line stands once the nearer group is drawn
  out, and only its lane from chip to chip can follow.
- **An edge connector the bus reaches on both faces,** which `bus_plan` leaves to
  the router: the row model has one face a row.
- **A small pour kept whole.** The solve prices a run on a plane's layer,
  but not which pour it cuts there; the step names those it cut
  (`pours.cut_pours`). Pricing a cut through a pour other than the layer's
  largest, or keeping that pour's region whole, would protect it.
- **A layer left for the nets that cross the bus.**
- **Feedback from `route.py`:** failures that name bus copper as the blocker
  sent back to the step as reservations.
- **Which nets get planes, and where:** review the planes the routing skills
  pick (the nets, each one's layer, the pour's extent, rails sharing a layer)
  and measure it in the whole-chain A/B.
- **The arrays' fanout, finished:** a drop's via is placed in its pour's
  outline, not its fill -- on the zynq DDR, KiCad's own refill leaves
  several balls of both arrays (U2's GND B1, M9, T9, ...) an island the fill
  does not reach.

### Next, the whole route (`whole_*.py`)

- **The geometry in board xy, finished.**
  [`whole_embed.py`](#the-geometry-in-board-xy-whole_embedpy) runs in every
  loop round, after the geometry. The solve still
  places every crossing and change along the route with no knowledge of the
  board's free space in x and y, and this stage still starts from the
  geometry's one-dimensional layout. To try:
  - **the solve told what the cells know, further:** the layer walls
    ([the solve](#the-solve-whole_solvepy)) tell the round's solves which
    layers are shut across a lane's way before they plan. Left: a pair whose
    end is laid on a shut layer has no change at its tooth, so its wall can
    only be broken -- the ends are what must hear of it; the band a wall is read in is a
    judgement; and `whole_cells.py` and `whole_embed.py` each read the fixed
    copper for themselves, where one reading should serve both;
  - **a starting layout of its own:** drawn from the frame and the solve
    alone, with no LP, so a round does not pay for the geometry's LP first
    and a lane's side of each piece of copper is not the side that layout
    happened to take; then the stage in the loop in the geometry's place;
  - **a lane's side of a piece of copper chosen here:** no move takes a lane
    to the other side of a pad; a side chosen by counting the lanes that fit
    each way round it;
  - **rounds that always settle:** on many buses points are still moving
    when the rounds reach their limit;
  - **no crossing left standing:** each rule's cap holds two things on their
    sides along that rule's own line, which does not rule out two lanes of a
    layer ending crossed: that is seen during the rounds on plans whose
    starting layout has breaches. The stage counts such crossings in its log
    each round and sends none back; a crossing that stands after the rounds
    as a finding for the solve.
- **The source's far face, further** (the lead-ins of [the frame](#the-frame-whole_framepy)
  route its teeth today). Left:
  - **Teeth beside an earlier bus on every layer.** A tooth at the source's
    corner whose way out an earlier group's bus crosses on every routing
    layer has no way to leave. To try: the ends priced by another net's
    copper across a tooth's escape on every routing layer.
  - **Power pours split.** A bus's lanes under its source can cut a power
    pour into islands for the chain's plane repair to join (the plane grade
    names each). To try: a lane's run on a plane layer priced by the islands
    it would cut from its pour.
  - **The lead-in's own geometry.** It goes round the copper in its way but is
    laid as the frame draws it, fixed. To try: the destination's rings mirrored
    at the source (`braid.ring_spine` on the source's hull), so the geometry
    places those lanes as it places a ring's.
  - **Winding at the source.** A lane may leave a side face and go round the
    far face to the other side, as a destination's wound lanes do: the
    generated `wind_rot16_g3` routed source and destination swapped lays 14
    vias on three layers and 4 on four, where routed forward the winding cut
    lays 2.

- **The zynq's LVDS bus (U1 to U5).** The human runs
  every net from a dog-bone via at each array on one
  layer end to end, each layer's nets a family that crosses nothing on it and
  rings U5 to enter it from every side -- on B.Cu nested bundles round U5's
  bottom, far side and top, the far side's lanes outermost -- and runs B.Cu
  lanes through U5's field between its dog-bone vias. To try:
  - **each lane's own route coordinate in the solve:** the trunk runs from
    U1's centre to U5's, and a millimetre of a lane leaving U1's east face
    advances route u by a quarter to a sixth of that, so every room and
    window the solve measures in u is that much too short for it -- each
    crossing and change at a place on each of its lanes instead, its rooms in
    that lane's millimetres;
  - **the room in the corridor:** the part gates count a layer's room along
    the whole column, board edge to board edge; here the lanes pass the caps,
    T1 and X4 beside U5 with room to spare elsewhere on that column, so no
    gate binds.
- **A dive given its room.** A lane that leaves its ball on the surface and
  arrives at a dog-boned ball must change layer between the arrays -- for a
  pair, two barrels side by side through every layer. The geometry holds the
  nearest lane on every layer off each side of a change, and sends a via cut
  back where it cannot; but the solve places the change knowing only its
  stagger from the other changes and its room from its own crossings, so,
  told there is no room, it can only slide the change along the lane. Near
  the arrays, where the lanes leaving the same ball lines have not fanned
  out yet, a pair's change seldom finds its room wherever the cut leaves it.
  To try:
  - the solve judging the room before it places a change: a pair's change
    held off every lane's stub end at both arrays, its own and the other
    lanes', by the run those lanes need to fan out round its two barrels, as
    it is held off the teeth outside the bus (see "A change near a shared
    stub end");
- **Corners made robust.** Where two arrays stand a few millimetres apart and
  the lanes use two faces of one and every face of the other, nearly the whole
  route is corners: lanes from two faces merge at the source's corner, the
  bundle splits round the destination's, and the trunk hands lanes to the
  rings there. A corner is where the stages part: the solve and the geometry
  read every lane as an offset along one straight spine, so a lane that turns
  the source's corner and then runs across the spine has no slope the
  geometry can lay, and it is drawn through the corner's dog-bone vias; the
  trunk and a ring meet at the destination's corner with no order kept
  between their lanes; and a crossing or a pair's crossover the ends leave to
  the first millimetre past a corner has no room. The room itself is there: the
  cuts from corner to corner hold many times the lanes the plans send. To try:
  - **a corner suite of synthetic buses** -- two arrays at gaps of 2 to 6 mm,
    offset either way, lanes leaving one face or two, pairs crossed and not,
    passives at the destination's corners -- each routing clean in seconds,
    so a corner defect is found and fixed in isolation;
  - **coordinates that turn with the lanes:** source rings, as the
    destination's, for the lanes leaving the source's side faces, or each
    lane's own route coordinate along its corridor, a corner an arc whose
    lanes stack outward in their order;
  - **one order where frames meet:** the trunk's and a ring's lanes in one
    ordered set of columns wherever the two overlap;
  - **corner zones:** round each array corner no change, and no crossing but
    a stacked one (two lanes already on two layers there), with the ends
    told where each crossing can stand -- the stretch two lanes share
    -- and pricing one that only a corner zone offers;
  - **more ways out of a corner ball:** both faces, its own layer, and the
    room a neighbour's surface escape frees, so the ends can keep a corner's
    crossings out of the corner.
- **A pair's dive off the face.** The face band keeps every change a room
  past the source's near face, so a pair leaving a side face dives only after
  it has turned the corner, among the other parts there; the human dives
  such pairs a millimetre or two straight off the face. To try: the dive's
  window in the band where both legs' via sites are measured clear.
- **A change near a shared stub end.** Where stubs end together, a lane's
  change of layer keeps its end room, but its neighbours' lanes leave the
  same point the same way. To try: the window starting where the stacked
  neighbours have fanned aside.
- **One bar per rule in every stage.** The stages measure one rule with
  different numbers: the audit's pitch tolerance sits below the snap's share
  bar off the grid, a pair's dive is held a little short of the static
  clearance the lay asks, and no stage before the lay checks hole-to-hole
  between vias. So a plan that every stage passes can be refused at the lay
  by a few micrometres. To try: each rule's bar computed once, from the
  router's rules and grid, and read by the geometry, the polish, the audit
  and the snap.
- **A pair's crossover checked against its own path.** The snap picks a
  crossed pair's crossover cell by cell inside its search and never checks it
  against the path it then takes, so a pair can turn back through its own
  crossover's barrels and be refused at the lay. To try: once the path is
  found, the crossover's barrels as the pair's own obstacles outside its span.
- **Settings read off the board.** Some defaults still describe the benches:
  tolerances in millimetres rather than in pitches or grid steps, a trunk gap
  measured along x only, and a fixed list of reference prefixes taken for
  passives. To try: each read off the board -- tolerances as fractions of the
  pitch -- each judged on the recorded boards and the generated buses.
- **Via ends on two layers.** On more than two routing layers a lane ending
  at a via (a dog-bone, or a via in its pad) takes whichever layer the solve
  gives it there, and the via is dropped where the lane leaves on the ball's
  own layer (`whole_solve`'s via ends, the relayer). On two layers that is
  off: each such end is held on the layer the field laid its run, so its lane
  pays the escape via and a change besides. To try: the same via ends on two
  layers, the relayer moving a run between F.Cu and B.Cu. It changes default
  two-layer routing, so it is judged on the generated two-layer buses and the
  recorded boards before it ships.
- **Parts in the solve.** The solve counts the lanes that fit past a part on each
  layer, not which side of it each passes: the geometry decides that afterwards,
  from where its first pass laid them. A part as a fixed slot in the solve's lane order, on its layers,
  would make the side a decision of the solve's own, priced with everything
  else, and passing under it on the other layer one more choice:
  - **Round its end or under it:** a lane found blocked gets its change
    planned, and crosses under the wall where going round its end would cost
    fewer vias (`wall_dst_g60`: 10 vias under it, 4 round it). The solve
    weighing the two, the length round against the vias under.
- **A row of islands, one side.** The geometry decides a lane's side of
  each island apart, from where its first pass laid the lane; nothing keeps a
  lane on one side along a row of them, so a header's pins, or a two-pad
  part's pads lying along the lanes, stay one island and no lane runs between
  them. A lane's sides along a row, changing at one gap at most, would let it.
- **A dead band in the decisions.** The two machines part on choices that turn
  on the last digits: on zynq K42 a stub join 9.4 µm apart in the polish, from
  geometry 6e-14 mm apart, decides a side flip the Mac takes and Linux does
  not. A choice -- a side flip, a cut, a finding counted at its bar, an end
  taken over another -- made only when it gains more than a small tolerance,
  and held otherwise, lets such differences pass without tipping it. To try:
  find each such threshold in the loop (polish, snap, audit) and the ends'
  ranking, give it a tolerance well above the machines' numeric noise and
  well below a grid step, and compare the two machines round by round.
- **DDR bit swaps as variables.** A DDR controller usually lets the DQ bits
  within a byte lane be swapped, and often whole byte lanes, each byte's
  strobe pair and mask going with it. The rules are the controller's own
  (some keep a bit for write leveling), so they are declared, never guessed:
  a board file cannot say them. The crossings come from the ends'
  permutation, so a move in the ends search that gives a net another ball of
  its byte lane at one end (the net there taking its ball) can remove most of
  a byte lane's crossings, and their vias; a byte lane moved whole, the
  crossings between lanes. The search prices such a move as it prices any
  other. It needs: the swap groups from the user; the swapped nets written to
  the board's pads and named in the JSON summary, for the schematic to be
  updated to match; and a census apart from the human's, whose board was
  likely swapped by its designer already and whose netlist is no longer the
  same.
- **Round 1 passing: the side of a small part.** The geometry chooses each
  island's side from a room estimate the LP then cannot always hold; a side
  the first geometry pays for could be flipped within the round, or the room
  estimate made the LP's own.
- **A review's open findings:**
  - an island's room is measured alone (its neighbours' pads aside);
  - a lane paid across another lane's end, stub or stub via is never fed
    back;
  - history cannot buy a via -- a hard layer cut for a static that survives
    its flip could;
  - a pair's pose or crossover shortfall carries no place for the loop;
  - the snap reserves a crossover's dive room where the audit asks its
    crossover room;
  - with the pairs laid first, a pair's dive barrels do not see the singles'
    lines;
  - a crossover's two barrels ignore the hole-to-hole rule;
  - the snap rounds to the grid as `round(x / g)`, the router as
    `round(x * inv_step)`;
  - the geometry's slope correction leaves its flat cut unscaled;
  - a via is placed where its column was not checked;
  - end holds run along the spine, not the stub;
  - the smooth plan's pairs can turn past 45 degrees within one turning run.
- **Units.** `rules.py`'s margins on `via_need`, `lane_min` and `end_keep`,
  the braid's planning distances the whole route starts from, and the snap's
  `W_DEV` are millimetres where they should be the rules' units.
- **Speed.** Of the geometry's time, the LP in HiGHS is about 60% and the
  islands' sides a seventh, most of that the Python of each island's reach.
- **Memory.** `braid.py` pins HiGHS at import, which loads `scipy.optimize`
  in stages that solve no LP.
- **Intra-pair skew:** nothing plans a pair's two legs to one length; a skew
  term in the snap's pair search, or a serpentine the geometry reserves.

### Then

- **The `.kicad_dru` read with real layer names inside the turned frame:** a
  per-layer rule lands on the opposite face for a back-side part (shipped
  `py_router` code: `bga_fanout`'s flipped frame).
- **`bga_fanout` keeps an escape only the routing clearance off an
  unplated hole.** Its escape and jog checks (`bga_fanout/__init__.py`)
  price an NPTH drill's edge at `clearance`, where `check_drc` grades copper
  to it at the NPTH-to-track floor (`NPTH_TO_TRACK_CLEARANCE`, 0.2 mm, or the
  project's `min_hole_clearance`): on a generated board an F.Cu escape ended
  0.11 mm from a 1 mm unplated hole, one TRACK-HOLE violation.
