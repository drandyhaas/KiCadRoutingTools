# Bus Routing

A board's buses -- the nets between two ball arrays (a DDR memory and its controller, an LVDS link), or between an array and a row of fine-pitch pins -- are routed by the **topo bus step, `awx/route_bus.py`** (experimental), before the other nets. What it leaves, `route.py` routes net by net.

`route.py` had a bus mode of its own. It is gone; a command that still says `--bus`, `--bus-detection-radius`, `--bus-min-nets` or `--ordering bus` runs without it, and the run says so.

## Buses between two arrays: the topo bus step (experimental)

`awx/route_bus.py` is the topological bus router of the `awx` research tree. Rather than routing nets one at a time, it plans a bus between two parts whole (both ends of every lane with the parts' whole fanout, the order of the lanes, which layer each runs on, where each changes layer) and then lays it. It is experimental. The [plan-pcb-routing](claude-skills.md#plan-pcb-routing) skill runs it as Step 1a, on the poured board and before any other fanout, and its Step 1a is the guide to running it and checking the result.

```bash
# The buses the step would route (read-only), and the parts it leaves to the router, each with why
python3 -X utf8 awx/route_bus.py board.kicad_pcb --find \
    --clearance-ceiling 0.1 --track-width 0.1 --fanout-track-width 0.0975 \
    --via-size 0.35 --via-drill 0.15

# Route them, in one call
python3 -X utf8 awx/route_bus.py board.kicad_pcb board_bus.kicad_pcb \
    --inproc \
    --clearance-ceiling 0.1 --track-width 0.1 --fanout-track-width 0.0975 \
    --via-size 0.35 --via-drill 0.15
```

- **The buses are the step's own choice** (`bus_plan`, at the sizes given). A bus is the nets between a ball array and either another ball array sharing 8 nets or more (the larger array the source), or a **row part** no track passes between the pads of at those sizes, whose lanes must arrive in its pins' order. Each row part is a bus of its own: off one face of the source those of 4 nets or more when one of them has 8 or more. Two-sided edge connectors and parts a track passes between the pads of are left to `route.py`. `--find` prints the plan, each bus and each part left with why, and the `--bus` line that names the buses; `--bus SRC:DEST`, repeated, names them instead (DEST a part, or several, `U4+U3`). There is no fanout mode and no layer list: the lanes run on every copper layer, the planes' included.
- **Each source's buses are one group.** One search, on the parts read as lattices, finds every lane's two ends together with the arrays' whole fanout -- every ball of the shared source and of each destination array served: let out on its own layer or by a via, dropped to its plane or strapped; the pads of other parts beneath and beside the arrays with them -- and the step lays it, the **shared field**. Every bus is then routed on that field at the same time, each in its own frame and its own process, their plans one **coupled solve** where their lanes cross or come close, and the buses' boards are merged. The groups go in turn, a memory bus's first, then the larger, each on the board the one before handed on, and no array belongs to two groups. A violation on the merged board between a bus's net and another net gives the other net back: the copper the step laid it is taken off and the net is left to `route.py`.
- **Sizes** are the routing CLIs' flags (`--clearance`, `--clearance-ceiling`, `--track-width`, `--via-size`, `--via-drill`, `--hole-to-hole-clearance`, `--board-edge-clearance`), an omitted one resolved as `route.py` resolves it; `--fanout-track-width` sets the escapes' track under the arrays. In a chain, pass `--clearance-ceiling` as everywhere else.
- **What it hands on.** The output is graded before it is handed on: the bus nets connected, no DRC violation on a bus net, and the board no worse than it came. When it passes, the output is the routed board, with its routed nets recorded as protected (#521) so `route.py`'s rips and the plane finalize leave them alone, and any net it left open is left to `route.py`. The poured nets the step laid copper of on the shared field (a plane ball's stub and via) are recorded protected too: a later step that rips such a net to retry a tap would take that copper from beneath the bus, where nothing lays it again. Otherwise the output is the board as it came and `route.py` routes the whole bus. The summary (`--json-out`, default `<OUT stem>.bus/summary.json`) names the nets routed and refused, and why, and holds the plan (the buses taken and not). Exit code 0 means the step wrote the output (#1738) -- the bus handed on routed and clean, or the output the input board as it came, both cases a board the chain carries on from. The summary's `exit` says which, and with several buses it is the WORST bus's status (the max over them): 0 every bus handed on routed; 1 one or more came through as they came, while the output may still carry the others routed; 2 the step's own check refused a bus (the turn back failed, its pull pads were not found again) and handed it on as it came. Each bus's own status is `buses[].exit` (and its record `buses[].summary`), which names every net refused. A non-zero process exit means no output was written: 2 for a usage error (a part the board does not have, a named bus sharing an array with another source's) or a `--src`/`--dest` bus whose turn into the flow frame failed, any other code otherwise.
- **One board is left.** While it runs, the step's stages hand one another boards in `<OUT stem>.bus/`. Once every bus is routed, only the output stays, with its project, and in that directory the logs, `events.jsonl` and the summaries. `--keep-work` keeps everything, to look into a run or to film it; a step that left a bus unrouted keeps everything too.
- Every ball of a bus array must leave the step served (escaped, dropped to its plane or strapped): `route.py` cannot reach a bare ball in a ball field, and a fanout run after the bus step finds the field already full. The skill's Step 1a says how to count them.
- **Recorded and replayed.** The step records its own invocation in the board's `redo_commands.sh` (#132) when `REDO_MANIFEST` is set -- its line alone: the stages it runs inside (a cap pass, each bus's own process) record nothing, and `--find` and `--src`/`--dest` runs are not recorded. `tests/stress/manifest_to_plan.py` converts the line into a GUI plan `bus` step, every flag intact (`--bus` as the step's `buses`, in order); it refuses `--find` (it routes nothing) and `--src`/`--dest` (one bus by itself, outside its group: a debugging aid). `python3 awx/route_bus.py --help` lists every option.

### In the GUI: the Bus tab

The plugin's **Bus** tab (after **Fanout**) runs the step as a child process on a snapshot of the open board, with the command a terminal would type (see the README's *Plugin Tabs*), and an AI plan's `{"action": "bus", "buses": [...], "params": {...}}` step runs on it: `buses` omitted is the buses the step finds itself; `params` are its options (`fanout_track_width`, `k`, `inproc`, `pack`) and the chain's sizes (`clearance_ceiling`, `track_width`, `via_size`, `via_drill`, `hole_to_hole_clearance`, `board_edge_clearance`). The plan executor waits for the child, applies its output to the live board and goes on. The child needs a Python with OR-Tools. The step keeps KiCad's `pcbnew` out of its processes (`swig_compat.keep_pcbnew_out`: OR-Tools and pcbnew cannot share a process -- WinError 127 on Windows either way, a crash in KiCad's bundled python on macOS), so KiCad's own Python serves once OR-Tools is installed in it. Its 2-D embedding's constrained triangles are shapely's own from shapely 2.1, and GEOS's routine called directly under shapely 2.0 (`py_router/constrained_triangles.py`; KiCad 10's bundled python on macOS is 3.9, which shapely 2.1 does not support) -- the same triangles. The tab's *Python* field names another python, and **Check Python** says what the one it has lacks.

### Progress events

The step writes what it is doing, as it does it, to `<OUT stem>.bus/events.jsonl` (`awx/bus_events.py`), one JSON object a line -- or to the file the `BUS_EVENTS` setting names. Every process of the step writes to it (the search of the group's ends and each bus's own process too), each line in one write, so `tail -f` follows the step and the Bus tab reads it into its rows. Nothing reads the file back into the routing. Every event has `v` (1), `t` (epoch seconds), `pid`, `stage`, `kind`, `group` (the source part: each source's buses are one group) and `bus` (`SRC:DEST`, or null for the group's own events), plus `phase: "capture"` in a bus's capture run.

| stage | kind | from | payload |
|-------|------|------|---------|
| step | start | the step | `board`, `out`, `buses` (the `--bus` specs, or null: the step finds them), `k`, `sizes` |
| step | plan | the step | `buses` and `left`, each `{src, dest, nets, why}`, and `router`, the buses left to the step's own router (when the step found them) |
| step | end | the step | `status` (0 every bus routed, 1 one or more left as they came, 2 refused), `out`, `summary` |
| group | start / end | the step | its `buses`, its `work` folder; its `exit`, `open`, `drc`, `walled` |
| capture | start / end | the group | the buses; each bus's `ok`, `secs`, `log` |
| ends | start / end | the group | the search's `exit`, `secs`, `log` |
| route | start | the group | the `buses` routed on the shared field, `negotiated` |
| bus | exit | the group | a bus's process ended: `exit`, `secs`, `log` |
| merge, grade | end | the group | the merged board's `conflicts` between buses; its `open`, `drc`, `walled` |
| router | start / round / end | the group, where its lanes left a net open | the `nets` the step's own router takes; each round's `open`, `drc`, `walled`; the `open` it ends with, `secs` |
| bus | start / graded / end | the bus's process | its `nets`, `k`, `work`; on the board: `vias`, `copper_mm`, `connected`, `drc`, `walled`; its `exit`, `why`, `routed`, `refused`, `secs`, `grade` |
| round | start | the bus's process | `round` (1: a bus runs one) |
| fanout, solve, loop, lay | start / end | the bus's process and its stages | the `round`; a fanout's (the bus's ends taken from the group's field) and a loop's `exit`, `secs`, `log`; a solve's `status`, `secs`, `crossings`, `proved`, `plan`, `obj`, `bound` (a loop's re-solves too); a lay's `lanes`, `vias`, `copper_mm`, `open`, `drc` |
| coupled | start / end / search | the bus's process; the coupled solve | a bus waiting for the coupled solve, then `joint`, `own`, `secs`; the solve's `status`, `secs`, `cost`, `bound`, `broken` of `couplings` |
| ends | progress | the search of the group's ends, while it runs: one row an order of the lanes, four side by side | `label` (`order 2`), `doing` (looking for places; making it cheaper), `left` of `of` (the lanes, balls and pads still to go), `secs`. The Bus tab shows it on the running stage: "order 2: looking for places, 12 of 230 still to go" |
| solve, coupled | progress | a long CP-SAT search, while it runs | `label` (the bound-raising or plan-finding workers, the coupled search), `best` (the best plan's cost, vias' worth; null before the first), `bound` (the cost the search has proved no plan can beat), `secs`. Read off the solver's own progress lines: a first or better plan at once, the same numbers again at most every few seconds. The Bus tab and the Autorouter's bus step row show them as "best, bound (gap % apart)" on the running stage |
| work | progress | each process of the step at whatever it is at, and the tools it runs (`route.py`, KiCad's fill) | `said`, in words, with the count of the loop at work: "grading the board: which balls are walled in (12/56)", "waiting for the group's coupled solve". A new thing at once, the same one going on at most once a second. The Bus tab shows it on the running stage of the event's bus or group; one that names neither is the group's at work |

### The ends, the solve and the loop

The group's ends are one negotiated search: every lane, pair, ball, pin and pad that needs copper waits in one queue, takes the cheapest way it can have, and puts off whoever is in its way. Four orders of the queue run at once, and the state worth the most is laid as the shared field. Each bus then runs once on it: a **solve** of every crossing and layer change (CP-SAT, the buses' coupled where their lanes cross or come close), then a **loop** that turns the plan into geometry, snaps it to the router's grid, audits it and solves again with what the audit found, and finally lays the copper.

- Every solve runs under one CP-SAT seed (`BUS_SEED`, else 1), so the same board and seed give the same plan.
- **The loop** (six rounds at most) sends its findings back to the solve as cuts and history. Findings at a lane's ends, which no solve moves, are repaired where they stand: a via or a tooth nudged, a small part moved, a ball escaped again.
- A few lanes a lay leaves open are planned again by themselves on the laid board. When nothing was laid, a **last resort** lays a partial plan without the lanes the solve named.
- **`--escalation fab|board|off`** (default `fab`, route.py's own flag): a group of buses that still leaves a net open, a violation or a walled ball is routed again a rung down the fab ladder -- the lanes' track, the escapes' track and the via together, never the clearance -- each rung laid from the start, down to the policy's floor (`board`: the board's own minimums; `off`: no rung). Where only some of the group's buses left nets open, those buses alone are routed again at the rung's sizes and the other buses' copper is kept as it stands. A group whose search leaves a bus net without an end at the sizes asked for steps down without laying anything, where there is a rung. The result with the fewest nets open stands (of two alike, the one with fewer buses left to route again, then the earlier); the board's project floor is lowered to the copper it ships, and the bus nets delivered below the sizes asked for are listed in the summary's `design_rules`.
- `--rounds`, `--feedback-rounds` and `--round-edits` are taken, so that a recorded chain replays, and do nothing: a group runs one round. The step says so.
- **`--pack`** (off by default; the setting `BUS_PACK=1`): after the lay, each single-net lane is pulled taut against its neighbour and laid again as packed octilinear copper. The packed board is graded as the lay is and kept only where it has no more nets open and no more DRC violations than the lay; otherwise the lay stands. A differential pair, and a lane the lay necked, stay as laid.

![The group's ends, the solve and the loop](bus-rounds.png)

*Drawn from `diagrams/bus_rounds.mmd` by `diagrams/render_mermaid.py`.*

`awx/README.md` ("How it works") has every stage in detail.
