# Deferred audits (`--defer-audits`)

A route step ends with a fixed set of passes over the board it wrote. Some
change copper, one can revert the step, and the rest only report. In a chain
of several `route.py` steps over one board (one step per route group, then
every other net) each reporting pass ran once per step, on a board the next
step was about to change.

`route.py --defer-audits` is for every route step of a chain **but the last**.
The step skips its reporting passes and records what it owes in the output's
`.kicad_pro`. The next route step run **without** the flag runs them once,
over the whole board, and clears the record.

```bash
python3 py_router/route.py s4.kicad_pcb s5a.kicad_pcb --nets <group 1> ... --defer-audits
python3 py_router/route.py s5a.kicad_pcb s5b.kicad_pcb --nets <group 2> ... --defer-audits
python3 py_router/route.py s5b.kicad_pcb s5c.kicad_pcb --nets '*' '!...' ...
```

The routes each step lays are the same with or without the flag. One pass that
changes copper is left to the last step as well: the [last width
pass](power-nets.md#the-last-width-pass), which draws the power nets' tracks as
wide as they fit. What it widens is room a later step no longer has.

## What a step runs at its end

| Pass | Kind | With `--defer-audits` |
|---|---|---|
| Soft-joint bridge, KiCad-dangling split, strict collapse, dead-end / dangling-via / stacked-copper / orphan sweeps, rule-area edge split | changes copper | runs |
| Via-in-pad protection stamp (#962) | changes the board file | runs |
| Castellated-landing retract, DRC-floor writeback, protected-net, impedance, power-width and trade records (`route.py`'s `main`) | changes the board or its project | runs |
| Improvement gate (#600) | decision: can revert the step | runs |
| Shipped power, wide-net, via and rule rows of `design_rules` | reporting, read by `--strict-sizes` (the exit code) | runs |
| Skew and length-window rows (#1798, #1851) | reporting, against this step's own pre-cleanup snapshot | runs |
| Keep-away on the shipped board (#1146) | reporting, against this step's own `--keep-away` rules | runs |
| Final re-grade of the written board (#1069) | reporting | **deferred** (kept when the step owns a pour net) |
| Pour-cut audit (#1260) | reporting | **deferred** |
| Pad contact and graze audit (#1680) | reporting | **deferred** |
| Net keep-out and rule-area keep-out audits | reporting | **deferred** |
| Tap-via census (#1896) | reporting | **deferred** |
| Last width pass of the power nets | widens tracks | **deferred** |

The final re-grade stays in a deferring step that owns a pour net (one in its
`--nets`, or one whose copper it changed): the improvement gate reads the
re-grade of a pour net, so the gate's verdict is the same with or without the
flag.

## What the last step runs for the others

- **Final re-grade:** the nets the deferring steps would have graded are
  graded on the board the last step ships. Those it owns itself are in its own
  tally; the others are reported apart, in `regrade.deferred`
  (`graded_nets`, `broken: [{net_name, failed_pads}]`) and
  `JSON_SUMMARY_MIN.deferred_regrade`. They are not added to `failed`, which
  counts the nets the step owns.
- **Pour-cut audit:** each deferring step records the open pads of the pours
  it could cut, as read on its input board; the first step's reading stands.
  The last step compares the board it ships with that reading, so a row
  (`since_deferred: true`) covers every step since.
- **Pad contact, graze and keep-out audits:** they read the whole board, so
  the last step's reading covers every step.
- **Tap-via census:** over the plane nets of every step.
- **Last width pass:** each deferring step records its power nets and the width
  asked for; the last step widens them with its own.

## How a reader knows

A deferring step prints

```
DEFERRED (--defer-audits), NOT run on this step's board: final re-grade of the written board, pour-cut audit, ...
```

and carries `deferred_audits` in `JSON_SUMMARY_MIN` (the list) and in
`--json-out` (`{deferred: [...], run_by: ...}`). Its tally is its passes'
own, not a re-grade of the written board (`scope` reads `run`, and there is
no `regrade` key), so the chain's verdict is the last route step's, and the
checkers'.

The step that runs them prints `Deferred audits of N earlier route step(s) run
here, over the whole board: ...` and carries `deferred_audits_run`
(`{steps, audits, nets, still_owed}`) in `--json-out`.

## Rules

- The chain's last route step never passes the flag. `route_plan_check.py`
  refuses a plan whose last `route.py` step does (R20).
- The record rides in the board's tool records (`deferred_audits`), so a
  board with no `.kicad_pro` beside it cannot defer: the flag is ignored
  there, with a line saying so, and the step runs its own audits.
- A step the improvement gate reverts ships its input board, record included:
  what was owed before it is still owed, and it says so.
- A step without the flag that runs only some of what is owed (one run with
  `--quick 2` runs no final re-grade) clears nothing: it names the rest
  (`still_owed`, and `deferred_audits_owed` in `JSON_SUMMARY_MIN`).
- A step without the flag that has nothing to route runs none of them. It
  prints `STILL OWED: ...` and carries `deferred_audits_owed`, and the
  record stays as it was.
- `autoroute.py` passes the flag to every route call of a pass but its last
  when it routes one call per route group.
- On the GUI the Route tab's **Defer audits to a later route step** box is
  the same option (plan parameter `defer_audits`); it is not saved with the
  dialog's settings.
