# Rip-Up and Reroute

This document describes what happens when a route fails: how the router figures out which previously-routed nets are in the way, rips them up, retries, and then re-routes the ripped nets.

Implementation: `rip_up_reroute.py` (rip/restore), `blocking_analysis.py` (who is blocking, and the ranking), `single_ended_loop.py` (the main pass's N+1 ladder), `reroute_loop.py` (the reroute queue and its own ladder), `phase3_routing.py` (multipoint tap rip-ups), `obstacle_costs.py` (corridor avoidance).

A net routed by the run's [plan of all nets](planning-together.md) is not ripped: the plan is one consistent set. Where such a route is all that stands in an open net's way, the plan gives way to it as a whole (`net_rescue.plan_gives_way`, described there).

A net with vias that [chips on both faces](planning-together.md#chips-on-both-faces) share is ripped whole like any other. When its turn comes to be routed again, it starts from those of them that still have room (`mirror_pads.lay_again`).

## Command-Line Options

| Option | Default | Description |
|--------|---------|-------------|
| `--max-ripup` | 3 | Maximum number of blockers ripped up at once for one failing net; 0 rips nothing, the in-run plane finalize included |
| `--ripup-abandon-metric` | `stranded` | How a multipoint tap rip-up decides keep-retry vs abandon (see [Abandon metrics](#abandon-metrics)) |
| `--ripup-blocker-select` | `count` | Which blocker the rip-up ladder targets first: `count`, `near-target`, `bidir`, `mincut` or `cost` (see [Blocker selection algorithms](#blocker-selection-algorithms)). Also on `route_diff.py`, `route_planes.py`, `repair_planes.py`. Env override (route.py): `KICAD_RIPUP_BLOCKER_SELECT` |
| `--ripped-route-avoidance-radius` | 1.0 | Soft-penalty radius around a ripped net's former corridor (mm) |
| `--ripped-route-avoidance-cost` | 0.1 | Soft-penalty cost in the former corridor (0 disables) |

The GUI has `Max Rip-up`, `Rip-up Abandon Metric` and `Rip-up Blocker Select` in the Route tab's Parameters.

## When Rip-Up Triggers

Two mechanisms start a rip-up:

1. **Full A\* failure** — the search exhausts its iteration budget without reaching the target. The budget is `--max-iterations`, extended in further tranches while the search's closest approach keeps improving (#529, `KICAD_DYNAMIC_ITERATIONS=0` keeps the static cap). The router returns the *frontier*: the set of cells the search tried to expand into but found blocked, for both the forward and reverse direction.
2. **Early probe detection** — before attempting a full route, quick probes (default 5000 iterations, `MAX_PROBE_ITERATIONS`) run in both directions. If a probe gets stuck against obstacles rather than merely running out of budget, rip-up starts immediately — without burning a full A* budget first.

## Blocking Analysis

`analyze_frontier_blocking()` attributes the blocked frontier cells to previously-routed nets. For each routed net it computes the obstacle cells its tracks and vias occupy (path expanded by track width + the clearance the two nets' classes ask) and intersects them with the frontier. Blockers are then prioritized:

- Nets that are the **sole blocker** of every cell they block come first — ripping one is certain to free those cells.
- Otherwise nets are scored by `unique_cells + near_endpoint_unique + 0.5 × shared`, where `near_endpoint_unique` counts uniquely-blocked cells within 3mm of the failing net's source or target (blockages near endpoints are usually the decisive ones).

`filter_rippable_blockers()` removes candidates that can't be ripped: nets this run holds no custody of (it keeps this run's routes plus the pre-existing nets registered as rip candidates, see [Ripping Pre-Existing Routes](#ripping-pre-existing-routes)), and protected or KiCad-locked nets (#521; every other victim pick asks the same `rip_refusal`). Differential pairs are treated as one unit — P and N are always ripped and restored together.

The failure report printed to the console comes from this analysis ("Route stuck at (x, y) on F.Cu, blocked by: …"). A coverage line reports how many frontier cells were attributed to routed nets; the remainder is static, unrippable copper (pads, planes, pre-existing tracks, the board edge) — when that share dominates, ripping cannot open the frontier at all.

Two refinements sharpen the signal before ranking:

- **Fastest-failing direction.** The search runs from both ends; the side that died in fewer iterations is the constrained one, and its frontier is the drained pocket's perimeter (hugging track included). Attribution uses that side's cells rather than pooling both directions, so the broad flood cannot swamp the tight pocket. This applies in the single-ended, reroute, victim-retry, and multipoint tap paths.
- **Per-edge attribution (multipoint).** When several tap edges of one net fail, each edge is attributed separately against its *own* target, and the per-net results merge by taking each net's strongest edge — a net decisive at one edge is not diluted by edges it is irrelevant to, and a pooled "cell soup" can no longer promote a net relevant to none of them.

### Blocker selection algorithms

`--ripup-blocker-select` chooses how the candidates from the blocking analysis are ordered before the ladder starts ripping. The frontier is the *perimeter* of the reachable pocket, not the wall that actually separates source from target, so per-net cell counts can be misleading — the alternatives re-rank the same candidate set using better evidence:

- **`count`** (default) — the historical weighted-cell-count ranking described above.
- **`near-target`** — endpoint proximity first. The decisive last-mile blocker often hugs the failing pad but contributes only a handful of frontier cells, so the count ranking buries it under large far walls. Sort key: near-endpoint-unique cells, then unique, then count.
- **`bidir`** — both-directions boost. The search runs from both ends; a net attributed in BOTH directions' frontiers lies on a genuine separating wall, while a bystander boxed in behind one endpoint appears in only one. Both-direction nets get their weighted score doubled.
- **`mincut`** — soft-cost probe. The failing net is re-routed once on a clone of the obstacle map with every rippable candidate's copper converted from hard-blocked to a high soft cost; the copper the resulting path crosses is the true joint cut, and those nets are ripped first. If even the all-soft probe finds no path, the separating wall is static (unrippable) copper; the ladder still runs in legacy order, since ripping can free space for the via-placement and swap rescues even when no simple path exists. Costs roughly one extra A* search, on the failure path only.

- **`cost`** — the `count` score divided by the victim's re-route cost, `sqrt(pads) × sqrt(span)` (`net_cost.py`), so at equal blocking a small net is ripped before a large one. The `count` ranking correlates with victim size, because a large net has more copper in the way.

Validator-named blockers — identities proved by geometry validators such as via placement (the exact copper that vetoes a pad via) — sort ahead of every frontier-inferred tier under every algorithm.

With `--net-priority` ([Net Ordering](net-ordering.md#after-the-strategy)), the ranked candidates are then stable-sorted by priority, lowest first: a lower-priority blocker is ripped before a higher-priority one, and within one priority the algorithm's order holds. It only reorders the candidates (`mincut`'s probe order excepted), so a high-priority net is still ripped when the ladder needs it.

## Ripping Pre-Existing Routes

Copper already committed on the input board can be ripped in two ways.

**By default**, small pre-existing nets are rip candidates: a net that is unprotected (#521), not KiCad-locked, not zone-backed, not `!`-negated in `--nets`, and has at most 30 segments and 6 vias may be ripped when it blocks a net being routed. The rip is custody-backed: the victim is rerouted in the same run, or its original copper is restored, or -- when copper routed since the rip occupies its corridor -- at least its escape stub is kept (#468, #1156). The in-run plane finalize's pad repair may likewise rip a signal net that blocks a plane tap, under the same custody -- never a net that pours anywhere on the board, whether or not the finalize is repairing it (#1620), never a protected or locked net, and never a net the step's `--nets` negates (#1621); the finalize's reconnect sub-runs keep the same hands-off set. A run with no final reconciliation of its own (`final_reconcile=False`: the reconciliation sub-run, the finalize's reconnect and strap sub-runs) takes no pre-existing rip candidate unless its caller passes `rip_preexisting=True`. Such a run still has its casualty reconcile, but that only puts a victim's copper back where it is still clear and otherwise keeps a stub; the final reconciliation's retries, which could route the victim again, are what it lacks. `KICAD_RIP_PREEXISTING=0` and `KICAD_FINALIZE_RIP=0` switch the two off. The improvement gate still grades the result, so a run that broke more than it connected is reverted.

A rip candidate joins the set of nets the call's clearance stamps are priced for, so a `.kicad_dru` clearance rule that keeps groups of nets apart (`list_nets.py --route-groups`) leaves out of candidacy every pre-existing net -- default or `--rip-existing-nets` -- that would raise a stamp for the nets the call routes: a net an earlier step routed in another group. Otherwise routing the fast nets after the comparator inputs priced every fast pad at the inputs' 1 mm again, as one mixed call would. The run names the nets it left out.

**`route.py --rip-existing-nets PATTERN [PATTERN …]`** extends the authority past those limits to the matching pre-existing routed nets, whatever their size: when one of them blocks a net the router is trying to route, it may be ripped up and re-routed like an in-run net. Use it on a board that a previous run (or another tool) already routed and that now needs a new net threaded through congested copper. Pass `'*'` to allow any non-plane net. Protected nets need their exact name, and KiCad-locked copper is never ripped. The failure hint names which blocking nets this run could already rip, so the flag is only prescribed for the ones it would add.

One exception: the end-of-run reconciliation (see [After the Ladder](#after-the-ladder-the-recovery-tail)) auto-grants itself `--rip-existing-nets` authority over the pre-existing blockers that earlier failure hints named (#103, capped at 12; `KICAD_RECONCILE_RIP_ESCALATION=0` disables it). That escalation never takes a protected net, a plane-backed net, a net of more than 30 segments or 6 vias, or a net the caller excluded by pattern (`'!GND'` while planes pour in a later step is excluded *by plan*; read from the run's hands-off set, as the main pass's candidacy reads it, #1757), and the #572 lap-authority harvest applies the same guard; only an explicit operator `--rip-existing-nets` can override the last.

### When to grant rip authority — and when not to

`--rip-existing-nets` and `--force-reroute` are **permissions to destroy
already-routed copper**. The router will use them, and a rip whose restore is
refused — its corridor was taken by copper routed while it was out — leaves
that net broken. In the sets-21-27 corpus wave this was the single largest
source of lost connectivity, ahead of routing failure itself (#600): 7 of 99
boards, one turning a 3-pad problem into a 20-pad one while trying to fix it,
another losing 20 nets all of their copper.

Two things that are not obvious:

- **Scoping `--nets` does not protect you.** One board regressed from a retry
  naming three nets. It is the rip *permission* that does the damage, not the
  route *scope*, so "just retry fewer nets" is not a safety measure.
- **You usually do not need to pass anything.** The #103 escalation above
  already grants the reconciliation rip authority over the exact blockers the
  failures named, under guards (never protected, negated, plane-backed, or
  large nets). A plain retry gets targeted rip authority for free; `'*'` adds
  only the *untargeted* part.

In rough order of preference for a congestion retry:

1. **Re-run the whole signal step thinner** (fab-floor `--track-width`, finer
   `--grid-step`). Thinner is monotonically better on dense boards and destroys
   nothing.
2. **Plain retry with `--nets '*'`** — the in-run escalation supplies its own
   targeted authority: a named blocker of any size inside `--nets`, and outside
   them only a small one with no pour, so naming the failed nets gives up the
   rest.
3. **Named authority**: `--rip-existing-nets <the blockers the log named>`. The
   router prints exactly which pre-existing nets boxed each failure; ripping
   those is a decision, whereas `'*'` is a hope.
4. **`--rip-existing-nets '*'`** — last resort. Especially avoid combining it
   with `--force-reroute` over a large net list: that is the shape that cost
   `spartan6_4layer` 20 nets' copper.

Whatever you pass, the [improvement gate](#improvement-gate-600) is the
backstop: a run that ends net-worse is reverted rather than shipped.

## Improvement gate (#600)

At the end of a run `route.py` compares the board it is about to ship against
the board it was given, per multi-pad net, with the same authoritative
union-find `check_connected` uses:

- **lost** — connected before, broken after
- **gained** — broken (or bare) before, connected after

Copper the run took off another net's pad
([pad contacts](api-routing-config.md#pad-contacts-1680)) is left out of the
board it was given: it was a short and no join, and counted as one it had the
run refused, and the short back on the board, wherever its net found no other
way.

The run is **rejected** when it ends worse on **any** axis — more nets broken
than it connected, *or* more disconnected pads than it started with, *or* more
joins needed than it started with. All three must be non-worse to ship. A rejected run's output file is replaced by the input
board, because in every recorded case the pre-rip board was the better
artifact, and the chain keeps a board to continue from. The run exits 0 all the
same; with `--strict-outcome` it exits 5, for a script that must not go on from there.

**Neither axis may outvote the other**, and `spartan6_4layer` is why. Re-running
its wave command gives `lost 36, gained 43` — a net count that looks *better* by
7 — while the board's disconnected pads go `83 → 154`. The nets it broke were
far larger than the ones it closed. An earlier version of this gate compared
the two lexicographically with the net count first and shipped that board. Pad
count is the honest measure of how much of the board is unreachable, so a run
that raises it is worse regardless of the net tally.

**The joins axis (#1808)** covers what the pad count cannot see. Disconnected
pads are the pads outside a net's largest piece, so cutting an already-open
net's other piece into more pieces moves nothing: an open net taken from 2
pieces to 6, the same 5 pads stranded, used to grade as no change while
`board_score`'s `broken` rose by 4. Each net's entry now carries the joins it
still needs (its pad pieces minus one, within each board outline: the unit of
`board_score`'s `broken` and `joins_needed`), the run is rejected when their
sum rises, and a net that stayed open in more pieces is named in `fragmented`
(and on the head line, `cut N open net(s) into more pieces [net 2->6]`) even
when the sum does not rise.

This is still not an "any regression" test: a pass that closes five nets and
breaks one ships, provided the pad count did not rise — the recovered pads
outnumber the lost ones, which is exactly when discarding the run would throw
away more than it saves.

An equal trade on both axes ships, reported with both net lists named:
`bms_sensor`'s retry reproduced today closes the three nets it was asked to
close, breaks three others, and leaves the pad count unchanged. The operator who
passed `--rip-existing-nets` authorised that; what they could not do before was
see it.

```
IMPROVEMENT GATE: this run broke 3 previously-connected net(s) [/BMS.Can_L, /BMS.Enable_Out, V_+5V], worsened 0, connected 3 -- ACCEPTED
  broken by this run: /BMS.Can_L, /BMS.Enable_Out, V_+5V
  connected by this run: /CAN.Interrupt, /SPI.Clock, /SPI.Miso
  disconnected pads: 3 -> 3 over 43 multi-pad net(s)
```

**The one draw that does not ship is a pour trade**: it broke a net that owns
a pour (a zone net) to connect nets that do not. The run's in-run plane
finalize already tried to mend the cut before the gate grades it, so shipping
the draw takes power pins off their plane to buy a signal that is any later
step's ordinary retry; the board whose pours are whole wins the tie, and the
report says so on a line of its own. A pour's state has to be KiCad's for
this to mean anything: the gate's union-find reads pours through the raster
fill model, which can join fill islands KiCad's refill splits, so before it
acts on a rejection that rests on a pour net it re-grades those nets on
KiCad's exact fill of both boards (the CLI's input and output files; the GUI's
live board and a staged save of the change-set). One retry read as
trading GND for /P0.17 on the raster; KiCad had GND split on the step's input
already, so it was a plain gain and ships. Without a KiCad python the raster
grade stands. The JSON report names the pour nets among `lost` / `gained` as
`lost_zone` / `gained_zone`.

The raster also errs the other way, and that error used to pass unchecked
because it makes a run read *better*: it pours onto a pad that a thermal
relief or a foreign net class's clearance keeps KiCad's fill off, so a
fanout stub or tap the run removed read as no loss (`lost []`, accepted)
while the end-of-run re-grade, which reads such a net on KiCad's fill, named
it broken (#1619, #1620). So a pour net the final re-grade reads open while
the raster credits it is graded on KiCad's exact fill of both boards
whatever the verdict, together with every pour net the raster grades worse.
With no refill to be had, such a net that the re-grade charges to this run
(`broken_by_run`) takes the re-grade's reading, so the gate and the run's
summary agree.

The verdict is also emitted as a machine-readable `JSON_IMPROVEMENT_GATE:` line
(`lost`, `gained`, `worsened`, `fragmented`,
`disconnected_pads_before/after`, `joins_needed_before/after`,
`nets_compared`, `verdict`, `rip_cycle` when there is one (below), and, when a
poured net outside `--nets` got worse, `excluded_plane_nets` /
`rejected_on_excluded_plane_nets_alone`), so a chain can
assert on it instead of grepping prose. The `--json-out` file carries the
same report under `improvement_gate` (#1173), and after a revert it also
says `"shipped": "input board"`, with a `shipped_note` saying that its
tallies describe the rejected attempt, not the shipped board.

**The head line names every net it judged on (#1032)**, each list at its own
clause: `broke N [lost nets], worsened K [net before->after], connected M`.
`worsened` is a net whose disconnected-pad count rose without being newly
broken (it was already open), so it is not `lost`; the JSON `worsened` key
holds exactly the same nets. Each list is capped at six.
A pad-count-only rejection used to name nothing.

**A poured net outside a scoped call's `--nets` is still judged.** The in-run
finalize does not repair such a net (`finalize_excluded_nets`), so a lap that
cuts its pour leaves those pads open, and the gate counts them: shipping the
lap would ship the cut. Put the poured nets in `--nets` when the lap may cross
their pours, so its finalize repairs what it cuts. The gate says so when it
happens (#1114): such nets are listed as `excluded_plane_nets` in the JSON and
on a line of their own in the report, and when the verdict would have been
`accept` without them, `rejected_on_excluded_plane_nets_alone` is true and the
report says the verdict rests on them ALONE, with that remedy in place of the
advice below.

**If you see `REVERTED`, the retry did not fail to run — it ran and was
rejected.** Re-running it with *more* rip authority is the one response
guaranteed not to help; change the approach instead (thinner, finer grid,
different layer budget, or accept the open net and report it) -- unless the
report says the verdict rests on excluded plane nets alone, above.

**A RIP CYCLE is named across steps (#1807).** Each route step is its own
process, so a retry that broke what the step before it connected could not
tell, and a rejected trade was run again step after step with the same
report. Every gated step that lost or gained a net appends its trade (`lost`,
`gained`, `verdict`, and `attackers`: each lost net's rippers) to the board's
records, `kicad_routing_tools.route_laps` (the last four, the newest accepted
one always among them however many rejected retries follow it, through
`tool_records` on both fronts; a REJECTED step writes it too, into the
reverted output's project, because what it tried is news to the next step).
The next step's gate compares its own trade with the newest accepted entry --
the step that made its input board -- and prints `RIP CYCLE:` with the
contested set when it broke nets that step connected, or connected nets that
step broke by breaking others, or repeats a trade already rejected since. The
same goes into `JSON_IMPROVEMENT_GATE` as `rip_cycle` (`undone`, `redone`,
`contested`, `previous`, `repeats_rejected`, `attackers`). The contested nets
compete for the same room: route them together in one step's `--nets` with a
changed approach rather than repeating the retry. `JSON_SUMMARY`'s
`rip_attackers` (`{victim: [nets it was ripped for, in order]}`) is the
structured twin of `preexisting_rips`' `[was blocking ...]` text, which names
only the last.

`KICAD_IMPROVEMENT_GATE=0` disables the gate — for A/B measurement, or when you
deliberately want the regressed board on disk to inspect it.

**Both fronts measure and both revert**, by the same verdict from the same
engine code. Only the spelling of the revert differs, because the artifact
does: the file front rewrites the output as the input board; the GUI front
returns an empty change-set, which is a true rollback rather than an un-apply
because the plugin's applier runs *after* `batch_route` returns and therefore
never touches the live board. The GUI also receives the verdict as
`results_data['improvement_gate']`; diagnostics (`blockers`, `pad_pairs_open`,
`boxed_in`) survive a rejection, since they are what the caller needs in order
to try something different.

The gate is skipped when it cannot mean anything: a run whose input board has
no copper at all (nothing to regress), an in-place run (`output == input`,
where no pre-run board survives to revert to), a `--quick 2` judging run (its
board is a diagnosis, not one to ship), and every nested `batch_route` —
the reconciliation sub-run and the plane finalize's reconnects all carry
`final_reconcile=False`, and only the run that owns the artifact gates.

## Progressive N+1 Escalation

For a failing net, the router escalates through rip-up rounds (`reroute_loop.py`):

1. **N=1**: rip the top-ranked blocker, rebuild obstacles, retry the route.
2. If the retry fails, the *new* frontier is re-analyzed — the next blocker is chosen from fresh data, not the original ranking, since ripping one net changes what's in the way.
3. **Slot-0 guard**: if the re-analysis names a *different* top pick than the ripped singleton, the refuted rip is restored and the fresh pick is tried **alone** once before extending to pairs. Without this, the ladder only ever grows a prefix around its first guess, so a wrong first pick contaminated every combination it would ever try.
4. **N=2**: rip the next blocker as well (now two are ripped), retry. And so on up to `--max-ripup`.

A history set of `(net, frozenset(ripped blockers))` combinations (recorded when a combination *succeeds*) prevents pointlessly re-ripping a combo that already worked once for this net; together with the N cap this guarantees termination. If all rounds fail, every ripped net is restored unchanged and the net is reported as failed.

On success, the ripped nets are appended to the **reroute queue**.

## Ripped-Corridor Avoidance

When a net is ripped, its former corridor gets a *soft* cost penalty (`compute_ripped_route_costs()`): cells within `--ripped-route-avoidance-radius` of its old segments and vias cost slightly more (`--ripped-route-avoidance-cost`) for every other net's subsequent routing; the ripped net itself never pays it. The net that triggered the rip-up therefore tends to route *near* but not *through* the freed corridor, leaving room for the ripped net to re-route along something close to its original path. This is a penalty, not a block — if the corridor is the only way through, it is still used.

## The Reroute Loop

After the main routing pass, `run_reroute_loop()` processes the queue of ripped nets:

- Each ripped net (or diff pair, as a unit) is re-routed with the current obstacle state.
- If a reroute fails, the same blocking analysis and N+1 escalation applies — a reroute can itself rip further nets, which join the back of the queue (cascading).
- Termination is guaranteed by the same combination-history and `--max-ripup` cap; the queue is processed linearly and only grows by successful rip-ups.

## After the Ladder: the Recovery Tail

A net still failed or open once the main pass, the reroute loop and Phase 3 are done gets up to five more attempts, all inside the shared engine (CLI and GUI alike), and all skipped by `--quick`:

0. **Own-requirement retry** (`net_rescue.own_requirement_retry`, #1618): a routing call prices every foreign obstacle at the widest requirement the class/type-scoped `.kicad_dru` rules make of its routed nets, so a net routed beside one held at 0.5 mm by such a rule is fenced out of gaps that are legal for it (the net classes are kept [net by net](api-routing-config.md#cross-class-clearance-kicad-maxclassa-classb)). When the net's own requirement differs from that shared one, it gets one whole-net retry at the run's own track and via sizes on a board-global map whose foreign copper is priced as THIS net requires. It is kept only when the net then grades fully connected, and it has no rip authority. It runs before the rescue, so a net that fits once its own clearance is honoured ships at full width instead of being narrowed. On a call whose routed nets share one requirement it has no candidate and does nothing; the outcome is `own_requirement_retry` in `JSON_SUMMARY`.
1. **Net rescue** (`net_rescue.py`, #331/#371): a scoped retry in a small window around the net's remaining gap, first at the run's own sizes on a finer grid, then at the fab-floor track width with the clearance stepped down toward the fab floor and smaller vias, never below the net's own class or rule floors and only as far as `--escalation` allows (under `off`, the finer grid is the only retry). Each below-nominal clearance is recorded in the clearance ledger, so `check_drc` grades at it. A pad with no copper gets a via with a short track first, held to the same clearance. It never rips: a committed edge must reduce the net's component count or it is removed again. `KICAD_NET_RESCUE=0` disables it.
2. **Terminal escalation**: a whole-net retry with track width and via size stepping down together toward the fab-tier floor, clearance never reduced. A rung is kept only when the net then grades fully connected; no rip authority. Every edge it (and the own-requirement retry) lays passes the rescue's own net-tie gate: a route that runs alongside a net-tie partner pad within clearance, beyond KiCad's waiver (the contact must lie on the net's own pad), is refused, so the net stays open and is reported failed rather than shipped with clearance violations (#1697). Nothing narrows under `--escalation off`; `KICAD_TERMINAL_ESCALATION=0` disables it. After it, a net that no order of routing joins as far from the board's edge as the project asks, and some order does at the fab floor, is asked once more nearer to the edge (`edge_descent.py`, [fab tier and escalation](configuration.md#fab-tier-options)); the outcome is `edge_rescue` in `JSON_SUMMARY`.

The rescue, the terminal escalation and the own-requirement retry print one line per gap attempt (#1806): the gap's two ends and length, its outcome (`joined (N -> M parts)`, `no route`, or `routed but joined nothing (undone)`), the searches it ran, their iterations and its seconds -- `gap 2/8 (131.400, 96.400) -> (133.630, 93.000), 4.07 mm: no route; 7 search(es), 1051944 iterations, 0.3s` -- and the whole-net retries report the same step to the GUI's progress callback; an escalation net's result line carries its total iterations. A long retry lap can then be told from a hung one. A gap that had no way is not searched again in a later pass or lap while its window is as it was -- its copper, pads, keep-outs and edge, the sizes it is asked at, what was refused at the net's pads --: the answer is the one it had, and the line says how often that was so (`2 time(s) as before, 0 search(es)`). The rescue asks its last rung first (`net_rescue._attempt_edge`): no rung before it has a track, a clearance or a via smaller than the last one's, so where that search runs out of ground on one side no rung has a way, and a gap in closed ground takes one search, not one a rung; where the last rung has a way the others are asked in their order, and the first that has one gives it. These searches are read for their path alone, so none goes through a whole room to say that it has no door: once the two short probes have ended, whether there is a way at all is asked of the map (`open_ground.between`), and a whole search looks only for one that is there; where there is none, that last rung's search goes once through the smaller of the two rooms, for what closes it. Ground that is closed so clear of the window's rim, with all of that side's copper in the window, is closed on the board (`net_rescue.Pocket`): the gap is not asked again in the far window, nor with other nets' routes moved where none of them comes near what closes that ground, nor without the mask's openings where none reaches there. These passes have no bound of their own beyond their per-gap and per-rung structure (up to 8 gaps per net -- in a run that plans its nets together (`KICAD_PLAN_TOGETHER=1`), 2(k-1) for a net in k parts, each part but the main one joined once and asked once in vain (`net_rescue._gap_tries`) --, the rescue's rung ladder or the escalation's up to 3 rungs, each search but that one budgeted at `max(--max-iterations, RESCUE_MAX_ITERATIONS)`), and every reconciliation lap, being a nested `batch_route`, runs them again for the nets it retries.
3. **End-of-run reconciliation**: a nested `batch_route` (`final_reconcile=False`) retries every incomplete net, and every rip victim still in custody, against the finished board, with the #103 rip authority above. Inside it, once the reroute queue has drained, a victim that would ship as only its escape stub because copper routed since its rip took its corridor gets that corridor back: the squatting nets are ripped and requeued, and the victim restored whole and protected from re-ripping (#622 victim-priority restore; `KICAD_VICTIM_RESTORE=0` disables it). The reconciliation runs up to three laps, and a lap's own rip victims have no later pass to retry them: a victim a lap leaves open becomes a target of the next lap, which routes it with the same authority on the updated board (#1554). After the laps, a net still open on the static box-in verdict (its search died with nothing rippable, typically a fine-pitch pad off the run's grid) gets one more lap at half the run's grid, with rip authority over the blockers the last lap named for it; the authority passes the same guard as #103's (protected, negated-by-plan and plane-backed nets are never granted, locked copper is never ripped). The lap is whole-board, so it is skipped, and says so, when that map would exceed `routing_defaults.FINER_GRID_RUNG_MAX_CELLS` summed over the routing layers (#1763; `finer_grid_rung.py`). The per-net rescue's finer grid cannot do this: it routes through free space only, and the walls around such a pad are usually copper this same run laid. A lap may pull out nets that were whole, so the board that goes on is the best of the one before the laps and those after each of them, not the last (`reconcile_laps.py`): the fewest open nets, then the fewest joins missing, then whole pours, then vias, then track. A worse lap does not end the laps, and the summaries of laps put back are named by a `JSON_LAPS_PUT_BACK` line.
4. **The nets still open, each asked together with the routes in its way** (`pour_cut_exchange.py`, `box_plan.py`): what is left open here is mostly a pin between two neighbours' tracks. It has no free way, and a route taken up for it finds no way back while *its* neighbours stand, so neither the rescue nor a lap that rips one net after the other joins it. For each net open on the board the laps hand on, those with the fewest missing links first, the step looks for the cheapest way over the ground of the routes it may move, and plans the net and the routes that way crosses again **together** ([planning together](planning-together.md)), in a box that reaches 24 tracks of the run past the way on every side, and where that is not enough 60; a route left with no way brings in the ones in its own way, up to three times. The plan runs at half the run's grid, or at the run's own where the box would hold more than a million cells a layer. A net with no way at the run's own sizes is laid by the narrower way found, and the others round it, as a piece of a pour is ([a piece the run's routes ring off](route-plane.md)). An answer is kept only if KiCad's own check then finds fewer links of that net missing and no more of any other's, and no new track stands too near another net's copper. The nets that stay open are asked for again with the held [lines that read a current](current-sense-lines.md) free to move too: one that gives way is laid again from its resistor to its chip, as a line of its own.

   What may move is what this step laid, and the escapes and stubs it was handed of a net it was given open; never other copper it was handed, locked or sense-held copper, a matched net, a routed pair, a net with a pour, or one the joint plan leaves to the search (a width it keeps along its whole route, a rule of its own). It is printed as `Open nets: ...`, and `JSON_SUMMARY.open_nets_asked` says which were joined, how many questions it took and the seconds. One time is 120 questions at most (searches for a way and plans in a box), 48 for a piece. Where that does not reach for every net each gets 10 first, and those left are asked on when all have had theirs; the nets not come to are named. A step that leaves nothing open asks nothing. No flag and no GUI control; both fronts ask.

A rip victim that ends the run without a successful reroute is restored at terminal failure; `terminal_restores` in `JSON_SUMMARY` names each with its outcome (`full` is the only success, `full_open` and `stub` ship broken). The [improvement gate](#improvement-gate-600) then judges the whole run.

## Abandon Metrics

When a multipoint net's tap route fails, Phase 3 rips blockers and retries
(`try_phase3_ripup` in `phase3_routing.py`). The retry can succeed *locally*
while the ripped victims — and nets they ripped in turn (the **rip tree**) —
end up worse off. The *abandon decision* arbitrates: keep the retry, or
abandon it, restore the net's original tap, and re-route the whole rip tree
around it (issues #85, #354).

`--ripup-abandon-metric` (GUI: Route tab → "Rip-up Abandon Metric"; env
override `KICAD_RIPUP_ABANDON_METRIC` for replay A/Bs) selects how the two
worlds are compared. All metrics except `stranded` compare the **retry
world** (retry kept, rip-tree victims re-routed around it) against the
**before world** (original tap, every rip-tree net as it was when first
ripped):

| Metric | Compares | Rationale / trade-off |
|--------|----------|-----------------------|
| `stranded` *(default)* | Root pads gained vs. pads on victims left with **no route at all** | The original #85 rule. Partial victim regressions count zero — they are usually greedy churn that later passes recover. Blind to partial losses; a victim stranded by the *retry* world vetoes the retry even if it would also strand in the abandon world. |
| `total-pads` | Total connected pads across root + rip tree | Symmetric; catches partial regressions. May veto retries whose partial losses would have recovered. |
| `complete-nets` | Count of fully-connected nets across root + rip tree (ties broken on total pads) | Aligns with how boards are graded (disconnected nets). Coarse: a net dropping one pad counts the same as one dropping all. |
| `congestion` | `total-pads` with each pad weighted `1 + min(foreign pads/vias within 1 mm, 24)/8` (range 1–4) | Boxed-in pads (few escape corridors) are unlikely to be reconnectable later, so losing one costs more. Reuses the #347 boxed-in-risk spatial hash. |
| `history` | `total-pads` with each pad weighted `1 + min(times its net was ripped or failed a re-route this run, 3)` (range 1–4) | Empirically-hard nets cost more to lose. Catches difficulty a static congestion proxy can't see (corridor shape, layer starvation). |
| `weighted` | Both weights multiplied | Congestion and history are complementary signals. |
| `probe` | `total-pads`, but a stranded rip-tree net is first probed (capped-iteration main-route attempt) in the **abandon world** (original tap guarded into the map); if it cannot route there either, it is lost either way and does not vote | Fixes the pessimism of counting a pad against the retry when abandoning would not save it. Probes the 2-terminal main route only; nothing is committed. |
| `weighted-probe` | `probe` filtering + `weighted` weights | The full combination. |

The rip tree itself (which nets participated, and each net's pre-rip
connectivity snapshot) is tracked by the #354 `rip_sinks` accumulator, which
also drives the abandon path's re-rip of every cascade victim so the kept
original tap can never be committed on top of cascade-era copper.

## Diagnostics

Every rip-up event is recorded in the per-net history (`record_net_event()` in `routing_state.py`): which net ripped it, at which escalation level N, and whether its reroute succeeded. For failed nets, this history is printed at the end of the run, and `routing_diagnostics.py` suggests parameter changes (e.g. raising `--max-ripup`, lowering clearance or track width) based on the failure pattern. Use `--verbose` for per-attempt detail.

## Tuning

- `--max-ripup 3` (default) resolves most single-blocker and double-blocker situations. Raise it on dense boards where failures persist — the cost is NOT purely time: measured on a 6-board chain A/B, `--max-ripup 5` beat 10 and 20 was worse than 10, because each extra rip level risks a permanent casualty -- a ripped victim whose corridor is taken while it is out cannot be restored (see `terminal_restores` in JSON_SUMMARY: `full_open` and `stub` ship broken). Treat 3-5 as the working range and escalate only on a specific failing net.
- Setting `--ripped-route-avoidance-cost 0` disables corridor avoidance; the triggering net will then happily occupy the freed corridor, making the ripped net's reroute more likely to fail and cascade.
