# Bus Routing

Some boards have **buses**: dozens of nets that run side by side from one large chip to another -- a DDR memory and its processor, an FPGA and a converter -- or to a row of fine-pitch pins. Routed one net at a time, the first nets take the room the last ones need. The **bus step** (`awx/route_bus.py`) plans such a bus whole before it lays any copper: where each net leaves each chip, in which order and on which layers they run, where each changes layer. Every other ball of those chips gets its way out in the same plan. It runs on the board with its planes poured, before the fanouts; the other steps route the rest.

It is **experimental** and **off by default**: `autoroute.py`, the plugin's Autorouter tab and the plan-pcb-routing skill run it only where you ask for it.

## Buses between two arrays: the topo bus step (experimental)

### Does this board have a bus?

Ask the step. It only reads the board, in a second or two:

```bash
python3 -X utf8 awx/route_bus.py board.kicad_pcb --find \
    --clearance-ceiling 0.1 --track-width 0.1 --via-size 0.35 --via-drill 0.15
```

It prints a `bus` line for each bus it would route and a `not taken` line for each part it leaves to the router, each with the reason. With no `bus` line there is nothing for it to do. (`kicad_files/ulx3s.kicad_pcb`, an example board here, has two.) A bus is the nets from a ball array to

- **another ball array**, 8 nets or more;
- **several ball arrays on the same lines**, such as two DDR chips on one controller: where 8 nets or more have a ball on the same three, each is laid to the one chip and on from there to the other, each differential pair kept together on both halves. `--find` lists the way from chip to chip as a bus of its own;
- a **row part** -- a QFN, a TSOP, a fine-pitch connector -- that no track passes between the pads of at these sizes: 8 nets or more, or 4 where another such part off the same side of the array has 8;
- a **row of small parts** on one line, such as coupling capacitors, 8 or more.

A part whose pads stand less than 3 mm from their balls is none: no lane fits between the two, and the fan-out and the router join them.

### Ways to run it

| You use | Do this |
|---|---|
| [`autoroute.py`](utilities.md#deterministic-plan-router-autoroutepy) | `--bus-step`: it pours the planes, routes the buses, keeps them only where the board is no worse for it, and does the rest. `--bus-step-too`: it routes the board without the step, then once more with it, and ships the better of the two boards |
| the plugin's **Auto > Autorouter** tab | *Bus step (experimental)*: *From the start*, or *A second time with it* |
| the plugin's **Bus** tab | *Run Bus Step*, then *Apply Result to Board* ([below](#in-the-gui-the-bus-tab)) |
| the [plan-pcb-routing](claude-skills.md#plan-pcb-routing) skill | say that the buses are to be routed by the bus step: it asks `--find` and plans the step (its Step 1a) |
| the command line | the two commands below, on a board whose planes `route_planes.py` has poured |

```bash
# The buses, and with them every ball of the arrays they join
python3 -X utf8 awx/route_bus.py poured.kicad_pcb bus.kicad_pcb --inproc \
    --clearance-ceiling 0.1 --track-width 0.1 --via-size 0.35 --via-drill 0.15

# The rest of the board: the autorouter's chain from there on
python3 -X utf8 awx/chain_after_bus.py poured.kicad_pcb bus.kicad_pcb routed.kicad_pcb
```

Give the step the sizes the rest of the board is routed at. The flags are `route.py`'s, and a size left out is the board's own (its Default net class); `--fanout-track-width` is the track under the arrays, where that has to be narrower. In a chain pass `--clearance-ceiling`, as everywhere else. `--bus U1:U2`, repeated, names the buses to route instead of all it finds (`U1:U4+U3` is one bus to two parts; two chips on the same lines are three buses, `--bus U1:U2 --bus U1:U3 --bus U2:U3`). `--help` lists every option.

To see it work, route an example board of this repository:

```bash
python3 -X utf8 py_router/autoroute.py kicad_files/ulx3s.kicad_pcb ulx3s_routed.kicad_pcb --bus-step
```

The 39 nets of its SDRAM and a row of 8 resistors are laid as buses, then the rest of the board: about five minutes on a Mac mini, no net open and no violation.

### What it needs

- **OR-Tools**, which no other step uses: `python3 -m pip install -r requirements.txt` installs it. In the plugin, the Bus tab's **Check Python** says whether it is there and offers to install it.
- **Time**: on 46 boards the step took 1 to 7 minutes for up to 60 nets (12 and 20 on two of them) and 5 to 30 minutes for 60 to 230 nets in several buses: Mac minis with other jobs beside it, on which it takes up to twice as long; [a table](../awx/README.md#results). The whole board took 11 minutes on the median of the 46 and up to an hour on the largest. `tail -f bus.bus/events.jsonl` follows it.
- **Memory**: these boards were told to keep to 4 GB (`KICAD_MEMORY_GB=4`, or 2.5 for the small ones). Half of them stayed under 1.5 GB, all the processes of the step together; the most, with nine buses off one chip, took 4.4 GB. Left to itself the step goes by the memory that is free, and runs fewer searches at a time where there is little: the result is the same, it only takes longer.

### What you get

`bus.kicad_pcb` with its project, and the folder `bus.bus/` with the logs and `summary.json`. For each group of buses the console says how the board stands:

```
route_bus: the group's ends left 0 open, drc 0, 0 walled on the board
```

These are the bus nets not joined, the violations the step made, and the balls and pads its lanes left no way out. (A group it laid again has the line twice: the last one counts.) A net it could not join, or one in a violation, goes back as it came, for `route.py`; the rest of the bus stays. `summary.json` lists the buses, each with its `exit` and the file (`summary`) that names its nets routed and refused, and why. Under `design_rules` stands all that was laid below the sizes asked for, under `pours_cut` each pour the lanes left in pieces, which the route step joins.

**The lanes are as wide as the step's track**, all of them, also those of a net class that asks for more. Theirs is drawn at the end, where there is room: once every net is laid and the lengths are matched, by [the finishing step](power-nets.md#the-finishing-step-power-tracks-as-wide-as-they-fit). Sooner it would take the ground that later nets and the meanders need.

**The lanes join the parts of their bus.** The resistor a clock ends on, a second chip on the same line or a test connector is joined after them, by the way it has in the [plan of all nets](planning-together.md), so that the others find theirs beside it: no lane moves for it. Where that plan has no way for it, `route.py` is asked for it by itself, and a pin that its way would shut in gets its own way with it. The console names what was joined. Where the board would grade worse for it, that pad is left to the route step.

**A net that the lanes have shut in is let out.** Sometimes a ball that no bus carries has a way on the board before the buses are laid and none after, or a line of the bus itself finds none between the others, or, on a board of two layers, the lanes stand between the pads of a supply. The step then lays the two or three lanes in its way again together with it, a track aside. Where the way of such a supply would shut in the pin of another net, that net is laid with it. It does so before it tries anything dearer, such as laying the whole bus again, and once more before it hands the board on. Later steps can't: for them the lanes stand. The two lines of a pair don't move for it.

**The lanes keep one distance**, the step's clearance. Another net of the chips they end at may stand in a net class that asks more, a supply or a gate drive: the lanes stay that far off its pins, and a pin with no way out at that distance is left bare. The fan-out of its chip and `route.py`, which know every net's class, lead it out.

**The lanes are locked** in KiCad and recorded as protected (#521), so that no later step moves them. `autoroute.py` and `chain_after_bus.py` take the locks off when all is routed. After steps of your own, `autoroute.py LAST.kicad_pcb OUT.kicad_pcb --finish --given BOARD.kicad_pcb` does (BOARD: the one you started from); or unlock them in KiCad. Do not fan out a bus's ball arrays again: every ball of them is served, and the field is full. A QFN or connector a bus ends on is not done: the step lays the bus's pins alone, and the others are fanned out as usual.

### When something is left undone

- **A few nets open**: go on. The step has laid the buses once more from the next best of its plans, then tried finer sizes (`--escalation fab`, its default), and `route.py` routes those nets round the lanes.
- **A group was given up** (`the group is GIVEN UP`): where even the last size it may use leaves more than eight nets open, violations and pads walled in (up to sixteen are asked for once more, all together with the lanes in their way), the step hands the board on as it came, and the other steps route the buses net by net. Its lanes would stand locked in their way. More than eight lanes for which it finds no end at that size are reason enough, and then none is laid. That happens where the board's own rules leave no track between two vias of an array.
- **A bus came through as it was**: go on, the other steps route it net by net. The summary's `buses[]` says which (`exit` 1 or 2), and the file it names there why. Its top `exit` is the worst bus's: 0 every bus routed; 1 one or more as they came; 2 the step's own check refused one.
- **No output board**: only then is the exit code other than 0 (#1738). 2 is a usage error (a part the board does not have, one array in the buses of two sources) or a missing OR-Tools.
- **To see why**, run again with `--keep-work`, which keeps every stage's board in `bus.bus/` (as a step that left a bus unrouted does), and read `bus.bus/SRC-DEST.bus/group.log`, then `solo/DEST/bus.log` beside it (`neg/DEST/` in a group of several buses, `neg/U2-U3/` for one from chip to chip).

### What it does not do

- It matches no lengths itself: one of the last steps does, on the finished board ([Matched Lengths](matched-lengths.md)). It lays the nets of a DDR memory with that in mind: it prefers ways on which those of a byte, or the addresses, can still be drawn out to one another. Where the lanes have three layers or more it leads the tracks of a byte on one, never a plane's, as long as that costs no more than some three vias a track: a price, no rule. For each byte the console and the summary (`bytes`) say which layer it took, how many of its tracks run there, and what the others would have cost. What each net lacks, or has too much, of a length or skew rule of the board is named, group by group, on the console and in the summary (`length_groups`, #1363).
- It lays a group of buses at one clearance. A custom rule (`.kicad_dru`) that this and its sizes cannot hold is named, on the console and in the summary (`rules_not_obeyed`).
- It leaves coarse-pitch connectors to the router, and an edge connector the bus reaches on both faces.
- It leaves an array whose rows of balls stand too close for a track beside a via, at the finest sizes it may use: one of 0.5 mm pitch turned by 45 degrees, whose rows stand 0.35 mm apart on the board.
- It moves no part, but for a small one in a lane's way: an unlocked two-pad capacitor, resistor or ferrite by an array, by less than a millimetre.

### In detail

- **Each source's buses are one group**, planned together and routed at the same time, each in a process of its own. The groups go in turn, the one with the largest bus first, each on the board the one before handed on; no array belongs to two. The lanes run on every copper layer, the planes' included, at a price.
- **Also protected** are the poured nets the step laid copper of (a plane ball's stub and via): a later step that ripped such a net would take that copper from beneath the bus, where nothing lays it again.
- **Recorded and replayed.** The step records its own command in the board's `redo_commands.sh` (#132) when `REDO_MANIFEST` is set, and none of the stages it runs; `--find` records nothing. `tests/stress/manifest_to_plan.py` converts the line into a GUI plan `bus` step, every flag intact (`--bus` as the step's `buses`, in order); it refuses `--find`, which routes nothing, and `--src`/`--dest`, a debugging aid.
- **`route.py` had a bus mode of its own.** It is gone; a command that still says `--bus`, `--bus-detection-radius`, `--bus-min-nets` or `--ordering bus` runs without it, and the run says so.

### In the GUI: the Bus tab

1. Open the **Bus** tab (after **Fanout**). It lists the buses it finds, each ticked, and the parts it leaves to the router, with why. Untick what you do not want; **Add...** and **Edit...** name a bus yourself.
2. **Check Python**: the step needs OR-Tools. The tab uses KiCad's own Python and offers to install it there; the *Python* field names another one.
3. **Run Bus Step**. It works on a copy of the board in a folder of its own, with the command a terminal would type. The list shows each bus and stage as it runs; **Stop** ends it.
4. **Apply Result to Board** lists the changes and asks before it makes them; *Edit > Undo* takes them back.

The sizes are those ticked in the shared panel, an unticked one the board's own, and the *Escalation* choice is the panel's too. Each control is described in the [README](../README.md#plugin-tabs). The **Autorouter** tab runs the step with KiCad's own Python, whatever the *Python* field here names.

An AI plan's `{"action": "bus", "buses": [...], "params": {...}}` step runs on this tab: `buses` omitted is the buses the step finds itself; `params` are its options (`fanout_track_width`, `k`, `inproc`, `pack`) and the chain's sizes (`clearance_ceiling`, `track_width`, `via_size`, `via_drill`, `hole_to_hole_clearance`, `board_edge_clearance`). The plan executor waits for the step, applies its output to the live board and goes on.

Why a process of its own: OR-Tools and KiCad's `pcbnew` cannot share one (a clash of libraries on Windows, a crash in KiCad's Python on macOS), so the step keeps `pcbnew` out of its processes (`swig_compat.keep_pcbnew_out`). Under shapely 2.0 it takes its constrained triangles from GEOS directly (`py_router/constrained_triangles.py`): KiCad 10's Python on macOS is 3.9, which shapely 2.1 does not support.

### Progress events

The step writes what it is doing, as it does it, to `<OUT stem>.bus/events.jsonl` (`awx/bus_events.py`), one JSON object a line -- or to the file the `BUS_EVENTS` setting names. Every process of the step writes to it (the search of the group's ends and each bus's own process too), each line in one write, so `tail -f` follows the step and the Bus tab reads it into its rows. Nothing reads the file back into the routing. Every event has `v` (1), `t` (epoch seconds), `pid`, `stage`, `kind`, `group` (the source part: each source's buses are one group, with them those that go on from chip to chip) and `bus` (`SRC:DEST`, or null for the group's own events), plus `phase: "capture"` in a bus's capture run.

| stage | kind | from | payload |
|-------|------|------|---------|
| step | start | the step | `board`, `out`, `buses` (the `--bus` specs, or null: the step finds them) and their `groups` (`{SRC: [SRC:DEST, ..]}`), `k`, `sizes` |
| step | plan | the step | `buses` and `left`, each `{src, dest, nets, why}`, `router`, the buses left to the step's own router, and the `groups` of the buses (when the step found them) |
| step | end | the step | `status` (0 every bus routed, 1 one or more left as they came, 2 refused), `out`, `summary` |
| group | start / end | the step | its `buses`, its `work` folder; its `exit`, `open`, `drc`, `walled` |
| capture | start / end | the group | the buses; each bus's `ok`, `secs`, `log` |
| ends | start / end | the group | the search's `exit`, `secs`, `log` |
| route | start | the group | the `buses` routed on the shared field, `negotiated` |
| bus | exit | the group | a bus's process ended: `exit`, `secs`, `log` |
| merge, grade | end | the group | the merged board's `conflicts` between buses; its `open`, `drc`, `walled` |
| router | start / round / end | the group, where its lanes left a net open | the `nets` the step's own router takes; each round's `open`, `drc`, `walled`; the `open` it ends with, `secs` |
| bus | start / graded / end | the bus's process | its `nets`, `k`, `work`; on the board: `vias`, `copper_mm`, `connected`, `drc`; its `exit`, `why`, `routed`, `refused`, `secs`, `grade` |
| round | start | the bus's process | `round` (1: a bus runs one) |
| fanout, solve, loop, lay | start / end | the bus's process and its stages | the `round`; a fanout's (the bus's ends taken from the group's field) and a loop's `exit`, `secs`, `log`; a solve's `status`, `secs`, `crossings`, `proved`, `plan`, `obj`, `bound` (a loop's re-solves too); a lay's `lanes`, `vias`, `copper_mm`, `open`, `drc` |
| coupled | start / end / search | the bus's process; the coupled solve | a bus waiting for the coupled solve, then `joint`, `own`, `secs`; the solve's `status`, `secs`, `cost`, `bound`, `broken` of `couplings` |
| ends | progress | the search of the group's ends, while it runs: one row an order of the lanes, four side by side | `label` (`order 2`), `doing` (looking for places; making it cheaper), `left` of `of` (the lanes, balls and pads still to go), `secs`. The Bus tab shows it on the running stage: "order 2: looking for places, 12 of 230 still to go" |
| solve, coupled | progress | a search for the lanes' plan, while it runs: a CP-SAT solve, or the search a few lanes at a time that improves its plan | `label` (the bound-raising or plan-finding workers, the search a few lanes at a time, the coupled search), `best` (the best plan's cost, vias' worth; null before the first), `bound` (the cost the search has proved no plan can beat), `secs`. A first or better plan at once, the same numbers again at most every few seconds. The Bus tab and the Autorouter's bus step row show them as "best, bound (gap % apart)" on the running stage |
| work | progress | each process of the step at whatever it is at, and the tools it runs (`route.py`, KiCad's fill) | `said`, in words, with the count of the loop at work: "grading the board: which balls are walled in (12/56)", "waiting for the group's coupled solve". A new thing at once, the same one going on at most once a second. The Bus tab shows it on the running stage of the event's bus or group; one that names neither is the group's at work |

### The ends, the solve and the loop

The group's ends are one negotiated search: every lane, pair, ball, pin and pad that needs copper waits in one queue, takes the cheapest way it can have, and puts off whoever is in its way. Four orders of the queue run at once, and the state worth the most is laid as the shared field. Each bus then runs once on it: a **solve** of every crossing and layer change (CP-SAT, the buses' coupled where their lanes cross or come close), then a **loop** that turns the plan into geometry, snaps it to the router's grid, audits it and solves again with what the audit found, and finally lays the copper.

- Every solve runs under one CP-SAT seed (`BUS_SEED`, else 1), so the same board and seed give the same plan.
- **The loop** (six rounds at most) sends its findings back to the solve as cuts and history. Findings at a lane's ends, which no solve moves, are repaired where they stand: a via or a tooth nudged, a small part moved, a ball escaped again.
- A few lanes a lay leaves open are planned again by themselves on the laid board. When nothing was laid, a **last resort** lays a partial plan without the lanes the solve named.
- **`--escalation fab|board|off`** (default `fab`, route.py's own flag): a group of buses that still leaves a net open, a violation or a walled ball is routed again a rung down the fab ladder -- the lanes' track, the escapes' track and the via together, never the clearance -- each rung laid from the start, down to the policy's floor (`board`: the board's own minimums, and with no `--clearance-ceiling` the board's [own rules](configuration.md#the-boards-own-rules---escalation-board) are kept, its project too; `off`: no rung). Where only some of the group's buses left nets open, those buses alone are routed again at the rung's sizes and the other buses' copper is kept as it stands. A group whose search leaves a bus net without an end at the sizes asked for steps down without laying anything, where there is a rung. The result with the fewest nets open stands (of two alike, the one with fewer buses left to route again, then the earlier); the board's project floor is lowered to the copper it ships, and all it laid below the sizes asked for, on whatever net, is listed in the summary's `design_rules`.
- **Before any rung**, what is cheap is mended where it stands: single nets the lanes left open are routed by the step's own router (`route.py`, every lane held), and supply pads the lanes cut off their pour are tied to it. A rung is laid only where the board is not clean after that.
- **Laid once more**: where the lanes shut in a pad of the group's parts that nothing frees, the pad is given a via of its own, with it those that leave the part by the same side as it did, and the group is laid a second time, at the same sizes. The better of the two stands. The step then takes about twice as long. Where nothing else is wrong with the first lay, this comes before any rung.
- **A way kept for a net**: a single net that the lanes still leave open after the rungs, or a pad they still shut in, has its way found on the board without the lanes and kept there, and the group is laid once more round it. The better of the two stands.
- `--rounds`, `--feedback-rounds` and `--round-edits` are taken, so that a recorded chain replays, and do nothing: a group runs one round. The step says so.
- **`--pack`** (off by default; the setting `BUS_PACK=1`): after the lay, each single-net lane is pulled taut against its neighbour and laid again as packed octilinear copper. The packed board is graded as the lay is and kept only where it has no more nets open, no more DRC violations and no more pads shut in than the lay; otherwise the lay stands. A differential pair, and a lane the lay necked, stay as laid.

![The group's ends, the solve and the loop](bus-rounds.png)

*Drawn from `diagrams/bus_rounds.mmd` by `diagrams/render_mermaid.py`.*

`awx/README.md` ("How it works") has every stage in detail.
