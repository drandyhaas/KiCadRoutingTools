---
name: plan-pcb-routing
description: Analyzes a KiCad PCB file and creates a comprehensive routing plan. Examines components for fanout needs (BGA/QFN/QFP/PGA), identifies differential pairs, categorizes power/ground nets, and presents a step-by-step routing workflow with explanations.
---

# Plan PCB Routing

When this skill is invoked with a KiCad PCB file, perform a comprehensive analysis and present a routing plan to the user.

## How to run this skill

**Step 0 first, always.** Then Step 1 onward in order, and Step 9 last: it
emits the plan as an executable artifact and then PROVES it, with a checker
that refuses by name rather than a paragraph you are trusted to have read.

**Settle one question before the first chain: whose rules does the project
hold?** Step 4's "Whose rules does the project hold?" decides it once, and
every sizing rule after it (the fab floor, the escalation policy, the
DRC-settings writeback) is conditional on the answer.

There is no driver here, and that is deliberate (the staged placement drivers
were retired too, for `/plan-pcb-placement`). Routing's failure mode is the CHAIN
being wrong, not a judgement being wrong, so what this half needs is a checker
over the plan, and it gets one: routing stages encode the copper chain, which
the engine moves underneath them.

### Who is in the seat here

**In the routing half, YOU PLAN and the scripts EXECUTE.** You choose the
chain, the nets and the parameters, and you read the failures; `route.py` and
its siblings lay the copper. You do not hand-place copper -- the one exception
is a hand join checked by `check_join.py --keep-staged` after the closing
`route.py` ("End every chain on route.py") -- and you do not work around a
checker that refuses.

That is the opposite of placement (`/plan-pcb-placement place`), where YOU DECIDE
-- which parts move, where, and why -- and the scripts legalize and measure. The test for
which mode you are in: **if the work replays from a recorded command list
without judgement, it is script work.** Routing passes it, which is why every
run here leaves a `redo_commands.sh` that replays with no model in the loop.
Placement cannot, and does not pretend to.

The tools are of two kinds, and the difference decides how you use one:

| | **ACTOR** | **INSTRUMENT** |
|---|---|---|
| what it does | changes the board | says what is wrong with it |
| here | `route_planes.py`, `bga_fanout.py`, `qfn_fanout.py`, `place_fanout_clearance.py`, `route_diff.py`, `route.py`, `autoroute.py --finish`, `awx/route_bus.py` where the user asks for the bus step (and `repair_planes.py`, for a board routed outside the chain only) | `check_connected.py`, `check_drc.py`, `check_complete.py`, `board_score.py`, `check_weird.py`, `check_cycles.py`, `tests/stress/kicad_drc_compare.py` |
| how you use it | name it in the plan and let it run | run it -- never optional |

`tests/stress/kicad_drc_compare.py` grades the board with KiCad's own DRC beside
`check_drc` and names the copper findings only one of them makes. It was never run
in run 29, where KiCad's DRC was the only channel that saw copper against a
part's own net-0 tab (#962, #994). It also reports KiCad's `connection_width`
webs and `starved_thermal` spokes on lines of their own (`connwidth=`,
`thermal=`; #406, #1334). Neither is part of its CONSISTENT verdict or its
exit code, so read them before calling a board done. `krt_registry` lists the
tracked tools outside `tests/`, so it does not list this one. "Verify Results"
(the example chain's Step 6) runs it and `check_cycles.py`, and says what to
read and what each exit code means.

Every runnable tool in this clone declares which door it serves and which of
those two kinds it is. The routing door's own view, with each tool's purpose:

```bash
python3 -X utf8 krt_registry.py --door routing
```

## Step 0: the placement gate -- is this board ready to route?

**Measure first, then decide.** A board whose parts are in the wrong places is
not a routing problem and no router setting fixes it: a part whose pad copper
lies outside the outline converts one-for-one into unrouted and broken nets,
because its nets cannot be routed at all.

```bash
mkdir -p wk        # neither tool creates it, and both write into it
python3 -X utf8 py_tools/check_assembly.py board.kicad_pcb --json wk/assembly0.json
python3 -X utf8 py_tools/board_score.py board.kicad_pcb <spec flags> --json wk/score0.json --quiet
```

`<spec flags>` are every spec the board declares (`--net-min-widths`,
`--impedance-nets`, `--length-groups`, `--min-track-width` /
`--min-via-diameter` / `--min-via-drill`), the same flags the final grade
passes, so the baseline grades the same components the routed board is
compared on; without them those specs read `ungraded`. Empty on a board that
declares none.

When placement left a floorplan intent, add `--intent <intent.json>` to
`check_assembly`: only then does it read the overlaps that run waived
(`overlap_waivers`, a declared pose's `accept_courtyard_overlap`), and without
it such a pair reads NOT BUILDABLE. A `NOTE: no --intent` beside the verdict
names the pairs a waiver could excuse.

**What each one is for.** `check_assembly` decides this gate: read its
`VERDICT:` line, **not** `blocking == 0`. `blocking` is only one of the
conjuncts that verdict is made of, so a board unbuildable through a
coincident-origin stack, a containment or pad copper off the outline reads
`blocking` 0 and is still NOT BUILDABLE. `board_score` decides NOTHING here —
record its `unrouted` and `broken` counts as the BASELINE you will compare the
routed board against at the end of the chain. One line of it to act on now: a
`LIBRARY PAD GAPS` line (`components.drc.library_pad_gaps`) counts pairs of
ONE footprint's pads closer than their clearance, which KiCad's DRC reports as
`clearance` errors on every layout of the board and no route can clear. Tell
the user before routing; `check_drc`'s WARNINGS name the pairs and gaps, and
what clears them is the board's to decide (a `.kicad_dru` clearance rule
that binds the pair, a pad or footprint `(clearance)` override, or a net tie).
A pair a rule already clears is not counted; "up to N" means a rule check_drc
cannot fully read may clear some of them.

Classify from the JSON fields, not from exit status: `check_assembly` exits 4
for any of its conjuncts, and the lines above its VERDICT name which one fired.

- **NOT BUILDABLE** -> stop. This is placement work. Use `/plan-pcb-placement place`
  for the placement alone, or `/plan-pcb-placement full` when the board needs both.
- **buildable** -> go to Step 1.

**Run both commands every time.** They cost seconds. A board handed over by a
placement run may come with that run's own grade; quote it beside your reading
so the gate is shown satisfied twice rather than assumed once. Never skip the
commands on the grounds that the placement run must have run them.

## Step 1: Load and Analyze PCB Structure

```python
import sys
sys.path.insert(0, "py_router")
from kicad_parser import parse_kicad_pcb
pcb = parse_kicad_pcb('path/to/file.kicad_pcb')

# Basic stats
print(f'Total nets: {len(pcb.nets)}')
print(f'Total footprints: {len(pcb.footprints)}')
print(f'Existing segments: {len(pcb.segments)}')
print(f'Existing vias: {len(pcb.vias)}')
```

Report to user:
- Number of nets, components, existing routing
- Whether this is a fresh board or partially routed

**Let the steps share what they parse.** Each step reads the board the last one
wrote, and the checks between them read it again. In the shell the chain runs
in, before its first command: `export KRT_PARSE_STORE="$(mktemp -d)"`, and
`rm -r "$KRT_PARSE_STORE"` after its last. Every text is then parsed once, and
its pours filled by KiCad once, by whoever asks first; nothing else changes.
(`autoroute.py` does so by itself.)

## Step 2: Identify Copper Layers

Check the KiCad file directly for layer definitions:

```bash
grep -E "^\s+\([0-9]+ \".*\.Cu\"" path/to/file.kicad_pcb
```

Report to user:
- Available copper layers (F.Cu, B.Cu, In1.Cu, In2.Cu, etc.)
- Whether it's a 2-layer, 4-layer, or multi-layer board

### Stackup Check (always run this early)

Inspect the stackup now, before planning, and report the verdict **at the top of the
plan report** so problems surface before any routing work:

```python
import sys
sys.path.insert(0, "py_router")
from kicad_parser import parse_kicad_pcb
pcb = parse_kicad_pcb('path/to/file.kicad_pcb')
for layer in pcb.board_info.stackup:  # List[StackupLayer], ordered top to bottom
    print(layer.name, layer.layer_type, layer.thickness, layer.epsilon_r)
```

- No stackup section, or all dielectrics with identical thickness and ε_r ≈ 4.5, means
  KiCad's untouched default. If the board also has impedance-relevant signals (see the
  speed detection in Step 4), lead the report with a clear warning: impedance and
  time-matching calculations will not match the user's fab, and `/recommend-stackup`
  should be run before impedance-controlled routing. Take plane-layer assignments from
  its output when available. **Carry the achievability numbers with that warning**
  (`impedance.achievability_note`, Step 10 rule 1) — on many 2-layer boards the honest
  verdict is that the target is neither achievable nor needed, and that is a stronger
  result than "skipped".
- A board with inner layers and no stackup: the widths and currents of its power nets
  are for 1 oz copper there, and inner copper is often 0.5 oz. `route.py` warns where
  power widths are given; put it in the report too.
- A 2-layer board with multiple differential pairs or planes-worth of power nets is
  itself worth flagging (no inner layers for reference planes).
- If the stackup looks deliberate, say so in one line and move on.

Report problems prominently but still produce the full plan - the user decides whether
to fix the stackup first.

## Step 3 (analysis): Check for Components Needing Fanout

Identify BGA, QFN, QFP, PGA, LGA, and other array packages that benefit from escape routing:

```python
for ref, fp in pcb.footprints.items():
    name_upper = fp.footprint_name.upper()
    pad_count = len(fp.pads)

    # Check for array / fine-pitch land/no-lead packages by name. Note 'QFP'
    # already matches LQFP/TQFP/VQFP, 'QFN' matches VQFN/WQFN/HVQFN, and 'BGA'
    # matches FBGA/UFBGA/TFBGA, so only distinct families need listing.
    needs_fanout = any(k in name_upper for k in (
        'BGA',          # ball grid array
        'PGA',          # pin grid array (through-hole)
        'LGA',          # land grid array (interior lands, e.g. LGA-12) - issue #144
        'CSP', 'WLCSP', 'WLP',  # wafer-level / chip-scale = micro-BGA, sub-0.5mm
        'CGA',          # column grid array
        'QFN', 'DFN',   # quad / dual no-lead (exposed-pad)
        'QFP',          # quad flat pack
    ))

    # SMD vs through-hole FIRST -- it gates everything below (#513 item 16).
    smd_count = sum(1 for p in fp.pads if p.drill == 0)
    th_count = sum(1 for p in fp.pads if p.drill > 0)
    mostly_tht = th_count > smd_count

    # A THT part's pins are reachable on EVERY copper layer -- there is no
    # "escape" problem to solve, so fanout buys nothing regardless of pad
    # count. PLCC/DIP/ZIF SOCKETS are the trap: a PLCC-44 THT socket's
    # staggered double-ring reads as a sparse uniform grid and used to be
    # misdetected as a BGA (rc2014_82c55_ide U1 -- nets near it burned >1M
    # A* iterations each behind a phantom exclusion zone, #513 item 16).
    # Wide-pitch (>=2mm) PGAs route fine without fanout too; only reach for
    # bga_fanout on a PGA when its channels are genuinely contested.
    if mostly_tht and 'PGA' not in name_upper:
        needs_fanout = False

    # Fine-pitch arrays strand even at low pad count: trigger by PITCH + interior
    # pads, not just pad_count > 40 (issue #144: LGA-12 at 0.5mm has only 12 pads
    # but its center lands box in). Compute the min pad-to-pad spacing and whether
    # any pad is interior (not on the bounding-box edge).
    if not needs_fanout and not mostly_tht and pad_count >= 6:
        xs = sorted({round(p.local_x, 3) for p in fp.pads})
        ys = sorted({round(p.local_y, 3) for p in fp.pads})
        def _min_step(v):
            return min((b - a for a, b in zip(v, v[1:])), default=999)
        pitch = min(_min_step(xs), _min_step(ys))
        minx, maxx, miny, maxy = xs[0], xs[-1], ys[0], ys[-1]
        has_interior = any(minx < round(p.local_x, 3) < maxx and
                           miny < round(p.local_y, 3) < maxy for p in fp.pads)
        # Fine pitch (<=0.6mm) with interior pads, OR a large multi-row part
        # AT FINE PITCH. Raw pad_count > 40 alone is NOT a fanout signal: a
        # 44-pin THT socket, a 2x20 header, or a 1.27mm connector trips it
        # while gaining nothing from escape routing.
        if (pitch <= 0.6 and has_interior) or (pad_count > 40 and pitch <= 0.8):
            needs_fanout = True

    if needs_fanout:
        # Analyze pad arrangement
        xs = sorted(set(round(p.local_x, 2) for p in fp.pads))
        ys = sorted(set(round(p.local_y, 2) for p in fp.pads))
        grid_cols, grid_rows = len(xs), len(ys)
```

### Buses: the bus step only where the user asks for it

The topo bus step (Step 1a, `awx/route_bus.py`), which routes a bus whole, is
**experimental and OFF** (`routing_defaults.BUS_STEP`). Do not plan it by yourself,
not because the board has a ball array or a DDR, nor because `--find` lists a bus:
the fanouts, the pair step and the all-nets step take those nets like any others,
as `autoroute.py` does without `--bus-step`.

Only where the user has asked in so many words for the buses to be routed by it:
the step finds them itself, at the chain's sizes. Run its `--find` (read-only,
seconds; on a board with a ball array, `route_bus.is_array`: a BGA, an LGA with
interior balls) with the sizes Step 4 settles:

```bash
python3 -X utf8 awx/route_bus.py board.kicad_pcb --find --bus-step \
    --clearance-ceiling 0.1 --track-width 0.1 --via-size 0.35
```

Each line names a bus (source, destination or group, its nets, why it is one)
or a part left to the router with why; the last line is the `--bus` list. Put the
buses in the plan's report, plan Step 1a for every bus it lists (the step decides
which), and give the plan checker `--bus-step` too: it then refuses a plan that
leaves one to the fanouts (R21, with `--board`). Where the user wants to see both,
the board without the step and with it: "Both ways, where the user asks for it".

### Does this part actually BENEFIT from fanout? (check before planning it)

A name/pad-count match is a candidate, not a decision. Fanout (escape routing)
exists to solve ONE problem: pads that cannot be reached by ordinary routing
because neighboring pads at fine pitch box them in. Before adding a fanout
step, confirm the geometry actually has that problem:

1. **Through-hole part (most pads drilled)?** → **No fanout.** Every pin is
   reachable on every layer; there is nothing to escape. This includes
   PLCC/DIP/ZIF **sockets** (a PLCC-44 THT socket's staggered pin field looks
   like a sparse grid but is just a socket, #513 item 16), headers, and DIN /
   backplane connectors. Wide-pitch (>=2mm) PGAs also normally route fine
   without fanout.
2. **Wide-pitch SMD (>=1.27mm) perimeter part?** → No fanout; plain routing
   handles it.
3. **Interior pads at fine pitch (<=0.6mm)?** → Yes, fanout is needed: those
   pads are boxed in, and ordinary routing cannot reach them (Step
   5a-tuned-ii). **A perimeter at <=0.65mm with many pads (QFN/QFP), or a
   2-row SMD connector or socket at <=0.65mm?** → A candidate: compare it.
   Every perimeter pad faces outward, so the router can reach it without a
   fanout; the stubs commit each escape in advance, which can cost or save.
   The chain otherwise the same, an LQFP-48 at 0.5 mm routed worse with
   `qfn_fanout.py` than without (blocking 30 vs 25, vias 77 vs 70). On three
   corpus boards (same sizes on both arms) `--quick 2` moved blocking both
   ways (4 to 1, 8 to 4, 2 to 6) and the full route tied all three (blocking
   0/0, 1/1, 0/0; vias +6, +9 and -2 with the fanout), so a level-2 gap alone
   does not decide it. (All of it with the stub fanout; on a board with inner copper
   layers the default is the part's lattice now, which these figures do not cover.)
   Make the comparison when you first route the board,
   not after the retries: it costs one more route. Keep the fanout only when
   the FULL route is better (blocking, then joins_needed, then vias). These
   boards finish at the full level either way, so they do not show what a
   fanout does on a board that does not; one board is not enough to say
   which way it usually goes.
   **"Fine-pitch" is not one number in this file, and no sentence should be read
   as if it were.** It is the FANOUT trigger at <=0.6 mm interior / <=0.65 mm
   perimeter — the predicate in the code block above, the only executable one —
   and a different threshold everywhere else: <=0.4 mm picks the grid step and
   the working via, <=0.5 mm makes fanout REQUIRED on an interior-pad array and
   selects the underpad escape, <=0.8 mm gates the DENSE tier and the plane
   trunk width. Each site states its own number for that reason; a bare
   "fine-pitch" with no number means this trigger.
   Dense 2-row mezzanine/card-edge connectors at 0.4mm (CM4/CM5, 200+ pads)
   DO benefit -- use `qfn_fanout.py --escape-method underpad --allow-via-in-pad`.
   On the user's own rules (Step 4) leave the plane nets in its `--nets`: a ground pin
   between two fast pairs finds no room for its via after them, and no later step has a
   finer one.
   The same shape at a coarser pitch (a 2-row socket at 0.5 mm) has no
   measurement here: it is a candidate under the perimeter rule above, so
   compare it.
4. **Unsure?** The fanout tools now refuse or warn on wrong shapes
   (staggered arrays, non-arrays). Trust a refusal: if the tool says the part
   is not an array and the geometry checks above say the pins are reachable,
   plan ordinary routing instead of forcing a workaround.
5. **Start from the autorouter's list.** `python3 -X utf8 py_router/autoroute.py
   <board> /tmp/dry.kicad_pcb --dry-run` names in its `AUTOROUTE_PLAN` line the parts it
   fans out (`parts`) and the larger ones it does not, each with why (`not_fanned`). It
   takes a ball array deeper than two rows, or at 0.5 mm and finer, but none at 2 mm and
   wider, nor one that fills its board to the edge; a four-sided part at 0.5 mm and finer, or with more than 40 pads at 0.8 mm and
   finer; a mezzanine of 200 pads and more at 0.4 mm; and no other connector, socket or
   two-row part. The predicate above also flags USB sockets, DFN/SON parts and modules:
   what you add to that list, or leave out of it, is your decision, and wants the
   comparison of rule 3.

### Fanout Tool Selection

| Package Type | Tool | Notes |
|--------------|------|-------|
| BGA (SMD grid) | `bga_fanout.py` | Escape routing for ball grid arrays |
| PGA (through-hole grid) | `bga_fanout.py` | Same tool works for PGA |
| LGA / WLCSP / CGA (land/chip-scale grid) | `bga_fanout.py` | Grid escape; interior lands strand without it (issue #144) |
| QFN/QFP/DFN (perimeter SMD) | `qfn_fanout.py` | Quad/dual no-lead and flat packages. Its default `--method auto` lays the part's lattice on a board with inner copper layers and the stub fanout on a two-layer board; leave it unset (`--method stubs` / `--method lattice` force one) |
| **AQFN / staggered multi-row no-lead** | `qfn_fanout.py` **`--escape-method underpad --allow-via-in-pad`** | Inner rows the surface fan cannot reach - see below. **Never `bga_fanout.py`** |
| DIP/SOIC (through-hole/SMD rows) | None needed | Standard routing handles these |
| An array that fills its board, less than two rows from the edge on every side (the contacts of a module that is soldered onto another board, an interposer) | None needed | There is no ground round it to escape to: what is laid ends at the edge of the board. Routed from its pads |
| PLCC (SMD J-lead or THT socket) | None needed | Perimeter part; the THT socket's pins reach every layer. Never a BGA (#513 item 16) |
| Sockets / headers / backplane connectors (THT) | None needed | All-layer reachable; pad count alone is not a fanout signal |
| 2-row SMD connector or socket at <=0.65 mm | `qfn_fanout.py`, compared (rule 3 above) | Step 3's predicate flags it above 40 pads; route with and without |

### When to Use Fanout for BGA/PGA/LGA

**Rule: Use fanout for any grid array (BGA/PGA/LGA/WLCSP/CGA) with more than 2 pins
depth from outside to center, OR any fine-pitch (<=0.5mm) array with interior pads
regardless of pin count** — a small LGA-12/WLCSP at 0.5mm pitch boxes its center
lands in even though it has well under 40 pads (issue #144).

**Important:** Calculate ACTUAL depth by counting pads from the edge toward center, not grid size.
Many PGA/BGA packages (especially FPGAs/CPLDs) have hollow centers with only perimeter pins populated.

To calculate actual depth:
```python
# Check middle column from top edge toward center
mid_col = xs[len(xs)//2]
depth = 0
for y in ys:  # ys sorted from edge
    if (mid_col, y) in pad_positions:
        depth += 1
    else:
        break  # Stop at first empty position
```

Examples:
- 13×13 grid, fully populated → depth = 7 → **USE FANOUT**
- 13×13 grid, hollow center (3 rows populated) → depth = 3 → **USE FANOUT**
- 10×10 grid, hollow center (2 rows populated) → depth = 2 → fanout optional
- 4×4 grid, fully populated → depth = 2 → fanout optional

Inner pins beyond depth 2 cannot escape without fanout routing through channels between outer pins.

**Escape layers (multi-layer boards):** `bga_fanout.py` defaults to `--layers F.Cu B.Cu`
only. On a 4+ layer board, pass ALL the board's copper layers, e.g.
`--layers F.Cu In1.Cu In2.Cu B.Cu` — otherwise deep balls have nowhere to escape to
and those nets are dropped from the fanout. **Keep escapes off a poured INNER layer
with `--layer-costs`, not with a shorter `--layers`** (Step 10 rule 3). The two are
equivalent as a way to forbid: a negative cost filters the layer out of the engine's
list exactly as omitting it would. Prefer the cost vector because it is the same one
`route.py` takes (derive the plane map once and pass it everywhere), because a
positive weight lets you make a layer expensive instead of only deleting it, and
because `--layers` then keeps meaning "the board's copper stack" rather than a
per-step subset. Note the asymmetry: omitting the TOP layer promotes the next one to
edge-escape duty, while a negative cost on it is refused outright.
`qfn_fanout.py` is perimeter-only and doesn't take escape layers.

**Staggered multi-row no-lead packages (AQFN) - use via-in-pad (#500).** An
AQFN (e.g. `Nordic_AQFN-73-1EP_7x7mm_P0.5mm`, on osprey_kb / hex_gateway /
mikoto_nrf52840) puts its pads in TWO OR MORE staggered rows per side. The
surface stub fan reaches only the outermost row, so the default
silently drops the rest. Measured on osprey_kb U1 (78 pads, 39 nets):

| command | escaped | time |
|---|---|---|
| `qfn_fanout.py` (default stub) | 26/40 | 2.4s |
| `qfn_fanout.py --escape-method underpad` | 35/40 | 2.6s |
| **`qfn_fanout.py --escape-method underpad --allow-via-in-pad`** | **39/39, DRC-clean** | **2.4s** |
| `bga_fanout.py` | 39/39 | **2967s** |

So: **for any AQFN or staggered multi-row no-lead part, plan
`qfn_fanout.py --escape-method underpad --allow-via-in-pad`.** Via-in-pad is
what reaches the innermost row; without it 5 pads drop.

Do NOT send these to `bga_fanout.py`. It models a ball grid, and a staggered
package's two offset rows project onto each axis at HALF the real pad spacing -
so its detected pitch is half the truth, its escape budget evaluates to a
NEGATIVE via size, and it grinds for ~50 minutes to reach the same answer.
`bga_fanout.py` now refuses these outright with the qfn_fanout command to use
(override: `KICAD_ALLOW_STAGGERED_BGA=1`).

Spotting one: the footprint name contains `AQFN`, or the part has far more pads
than a single peripheral ring of its size would hold (73-90 pads on a 7x7mm
body), or `bga_fanout.py` reports a pitch that is half the name's `P<pitch>mm`.

**Crowded fine-pitch QFN edge (surface fan has no room):** if a `qfn_fanout`
stub (especially a diff pair) is boxed in by a neighbour pair and a foreign
track and the surface fan drops it, use `qfn_fanout.py --escape-method
underpad --via-size 0.45 --via-drill 0.25` (#164). It drops a through-via just
past each pad and escapes on an inner/back layer — straight out past the lateral
congestion instead of fanning into it (adjacent vias are staggered to clear).
Match `--via-size`/`--via-drill` to the board's fine-pitch via rule. If the
underpad run still **drops** a leg ("N dropped") because the via has no clear
room *outward* (a neighbour pad/track exactly one pitch away), add
`--allow-via-in-pad` (#161): the escape via may then sit on its own pad and
stagger *inward toward the chip*, away from the neighbour, instead of being
dropped. It still clears every other-net pad/via/track — it only gains
permission to overlap its own pad — so reach for it specifically when underpad
reports drops on a boxed-in fine-pitch pair.

**Size the escape via/track to the pitch BEFORE running fanout (issue #158).**
`bga_fanout.py` escapes one track down the channel between adjacent via columns —
at the **half-pitch**. So the via, track, and clearance must fit that half-pitch
or *every* escape grazes the neighbouring column's via by a few µm, and the fanout
still reports `failed: 0` (its success metric ignores sub-clearance grazes). The
budget, per array (measure each component's own pitch — they differ):

```
via_size + track_width + 2·clearance + margin ≤ pitch     (one escape track per channel)
via_size ≥ via_drill + 2·min_annular_ring,  track_width ≥ fab min track   (fab floors)
```

Don't just shrink the via against a *fixed* track — **solve for via AND track
together**, taking each down toward the fab floor as the pitch demands, and leave
a little margin so the result clears DRC instead of merely touching it. Read each
array's own ball pitch `P` (the min ball spacing — arrays on one board differ) and
the requested clearance `C` (Default net-class clearance from
`list_nets.py --design-rules`), plus the board's fab floors (`min_track_width`,
`min_via_diameter`/`min_via_drill`, annular ring), then:

```python
margin = 0.05                                  # slack: clear DRC, don't graze it
budget = P - 2*C - margin                       # room for one via + one track
track  = max(min(nominal_track, 0.15), min_track_width)   # keep a routable track
via    = min(nominal_via, budget - track)       # largest via that still fits
if via < via_floor:                # via fell below the floor -> thin the track to free room
    via   = via_floor
    track = max(min_track_width, budget - via)
infeasible = track < min_track_width or via < via_floor   # even fab floors won't fit
via_drill  = max(min_via_drill, via - 2*min_annular_ring)  # hold the annular ring at floor
# via_floor = max(min_via_diameter, min_via_drill + 2*min_annular_ring)
```

Pass the computed `--via-size via --via-drill via_drill --track-width track
--clearance C` to the fanout step. If `infeasible`, the pitch can't take a channel
escape even at the fab floor → for a POPULATED array prefer `--escape-method dogbone` (it never escapes fewer balls than underpad and matches the human idiom; this supersedes older underpad advice), else `--escape-method underpad`, and/or add
escape layers; don't ship the graze.

**Plan params can set ANY GUI option:** in the GUI's RESULT schema, each
step's `params` may include any option shown on that step's tab or the shared
options panel, keyed by its snake_case field name (`max_iterations`,
`max_ripup`, `grid_step`, `board_edge_clearance`, `hole_to_hole_clearance`,
`via_cost`, `heuristic_weight`, `turn_cost`, `ordering_strategy`, ...).
Unknown names are ignored with a note in the plan log. Use this to carry the
same values the equivalent CLI chain would pass (e.g. `--max-ripup 5
--grid-step 0.05`), so a GUI plan run matches a stress run step for step.
(Leave `max_iterations` at its default — the engine self-budgets, #529.)

**Why this heuristic matters for the GUI:** the plugin runs `/plan-pcb-routing` in
*plan-only* mode — it never executes the fanout and never runs the DRC↔smaller-via
retry loop, so it cannot discover a too-big via after the fact and shrink it. The
plan must therefore carry via/track that are **already** DRC-safe for the pitch.
Computing them here — both dimensions, with margin, clamped to the fab floor — is
what lets the single fanout the GUI runs come out clean the first time.

Worked example (a 256-ball 0.8 mm-pitch BGA, clearance 0.1, fab floor track 0.1 / via 0.45):
`budget = 0.8 − 0.2 − 0.05 = 0.55`; track 0.127 → via = min(working, 0.55−0.127) =
**0.42** (≥ floor) → DRC-clean, vs the Ø0.5 the net-class default would have used
(163 grazes). At 0.4 mm pitch the budget forces both to the floor (track 0.10, via
~0.30/0.20 advanced); if even those don't fit, go `--escape-method dogbone`
(populated array; `underpad` only when no inter-ball gap site exists at all).
`bga_fanout.py` also warns `WARNING: escape via ... busts the half-pitch budget`
when handed infeasible params, but choose feasible ones here so it never fires.

**Clearance (#1529).** In a chain pass `bga_fanout.py` the floor as
`--clearance-ceiling <floor>` (with `--clearance <floor>`), as on the route
steps. A bare `--clearance` sets only the Default class: the other net classes
are honoured pairwise and KEPT in the output project, so a ball whose net sits
in a wider class is escaped at that class (and dropped where it cannot fit),
and a retry at a smaller bare `--clearance` does not move it.

**Always check the fanout escaped all requested balls.** `bga_fanout.py` ends with
`JSON_SUMMARY: {"component", "requested", "escaped", "failed", "unescaped_nets", ...}`.
A dropped ball is **removed from the output** and later fails signal routing as "no
rippable blockers", so it must be caught here. If `failed > 0`, retry the fanout with
more layers and/or a smaller `--clearance` (see "Escape clearance" below) before
moving on — do not start signal routing while balls are still dropped.

**If balls still drop on a dense, fully-populated array, switch to the dog-bone
escape:** add `--escape-method dogbone` with a small via/track for the pitch
(e.g. `--via-size 0.35 --track-width 0.12 --clearance 0.1` at 0.8 mm pitch). The
`channel` engine confines every layer to the gaps *between* ball rows, so a few
channels over-subscribe and the deepest balls can't escape; `dogbone` stubs each
ball to a via in the diagonal inter-ball gap (falling back per-ball to
via-in-pad), so it never escapes fewer balls than `underpad` at roughly half the
via-in-pad / IPC-4761 fab burden (#669: orangecrab U3 108/108 vs underpad's
104/108, with the 3 stranded balls unrecoverable by ANY later routing).
`underpad` (every via in its pad) is for arrays with **no legal inter-ball gap
at all** — WLCSP-class pitches where even a floor via busts the half-pitch lane
budget. Caveats (both grid escapes): diff pairs route **single-ended**, and
power/plane nets are skipped as escapes — but every skipped plane ball still
gets a **plane-drop via** (below), so nothing is left stranded. `auto` (the
default) retries channel's drops with `underpad` only — a dogbone-first retry
was measured and REJECTED as the default (#669 sets1-5 corpus A/B: +10
incomplete nets, +59 kicad DRC — dogbone gap vias claim inter-ball streets
that chains not authored for dogbone then collide with). So on a populated
array, `dogbone` must be passed EXPLICITLY, with via/track/clearance chosen
for it — which is exactly what this plan does.

**How humans escape big BGAs — and which of OUR tool options that maps to**
(survey of 54 human corpus boards with a real ≥100-ball array; the fanout
places vias itself, so this is about choosing its options, not via positions):

- **Dog-bone is the dominant human method at every pitch** (median 30–43% of
  balls; via-in-pad is ~0% on most boards, appearing only on a handful of very
  dense 6/8-layer designs). Roughly HALF of all balls get no via at all — the
  outer rings escape on the surface, rails connect into pours. Mapping: for a
  populated array prefer **`--escape-method dogbone`** — each ball vias in a
  free inter-ball gap and falls back per-ball to via-in-pad, so it never
  escapes fewer balls than `underpad` while keeping the inner-layer streets
  open. `channel` (`auto`'s first pass) already leaves the outer rings
  via-free; keep it for sparse/perimeter-heavy arrays and diff pairs. Note
  `auto`'s retry for channel's drops is `underpad`, NOT dogbone (#669 measured
  a dogbone-first retry worse as a default) — so a populated array gets
  dogbone only by passing `--escape-method dogbone` explicitly, with params
  chosen for it.
- **Rail balls under a pour need NO via when the pour is on their own layer**
  — the plane-drop pass (#424) detects this automatically when the pours
  already exist (the Step 1 pour runs before fanout): it prints `N pour-covered (no via
  needed)` and skips those vias (measured: 104 of 127 GND balls on a 285-ball
  BGA, ~100 via barrels kept out of the escape field;
  `KICAD_FANOUT_POUR_DIRECT=0` reverts). This is why Step 1 pours before fanout;
  put rail pours on the layers that carry the rail balls (the outer layer for
  a surface flood). This generalizes beyond BGAs: **choose each outer-layer
  flood net by same-layer SMD pad count** — every SMD pad of the flood net on
  that layer connects by fill contact with no via at all. `list_nets.py
  --power` prints per-net `(F.Cu n SMD, B.Cu n SMD, TH n)` for this choice;
  ignore the TH counts (barrels connect on every layer regardless).
- **Escape via, by pitch:** at 0.8–1.0 mm the median minimum via in the
  courtyard is 0.45/0.20; at ≤0.5 mm humans go to 0.28/0.15 and even
  0.25/0.10. Escape-track minimum: median 0.125 mm at coarse pitch, 0.089–0.10
  (the fab floor) at fine pitch. The computed budget-per-pitch above lands in
  the same range — trust it, and treat 0.25/0.15 as the floor for ≤0.5 mm.
- **Deep balls leave through the inners, not the surface.** Inner-layer share
  of courtyard copper: ~0–15% on 4-layer boards, 30–67% on 6/8-layer. Mapping:
  give the fanout the FULL `--layers` list, and keep the escape-depth inner
  layers ROUTABLE — on a 6-layer board that means at most ONE solid inner
  plane next to each outer (fine-pitch-BGA humans keep a median of ONE solid
  plane total; **pouring 2–3 solid inner planes on a 6-layer BGA board is the
  classic self-inflicted failure** — it leaves signals a 2-layer board).
  Rails beyond GND go as SPLIT region pours or late route+pour, not extra
  solid planes and not wide tracks.
- **Buses concentrate.** A RAM/DDR bus runs on ONE inner "highway" layer with
  a solid GND plane adjacent (plus the outers). Mapping: pick the highway
  layer at plan time, keep its `--layer-costs` at 1.0–1.5, and put the solid
  GND plane on the layer NEXT to it.

**Plane-net balls are dropped to vias automatically (#424).** With any escape
method, after the signal escape each SMD ball on a plane net — a net excluded
from the fanout with ≥ 6 balls on the part, or an excluded net that already
owns a copper zone, is declared in `--plane-net-layers`, or is a ground or a
supply, however few its balls — gets a via immediately: a dog-bone via in a free
inter-ball gap, else a via-in-pad tap. The Step 1 pour — run BEFORE fanout and
before any routing — picks these vias up at fill while the pour is
still intact, which kills the tap-behind-the-ball-wall failure class (#360)
and, with the default-on plane-fragility field, keeps the plane whole through
signal routing (measured: pour-first + fragility served 63/70 balls by fill
alone; pour-last served 0/70 — every ball needed repair welds). Consequences
for the plan:
- Keep excluding plane nets from the FANOUT's `--nets` — the exclusion is
  exactly what marks them for drops. (The ROUTE step later includes them,
  #562 — its pour-launch anchors and in-run finalize complete them.)
- Read `JSON_SUMMARY.plane_drop`: `unserved` is every plane ball left with no
  copper, with why, and `left_out` the other nets `--nets` leaves out, whose balls
  get nothing here. A supply among those that no name or part tells: name it in
  `--plane-net-layers` (or pour it first) and re-run the fanout.
- Pour the planes in Step 1, BEFORE fanout (see the Routing Order Rationale),
  so the drop pass sees real fill.
- The route step's plane finalize rarely needs to do more than verify under
  a dropped BGA (its oracle exits at round 0 on a healthy board).
- `--plane-drop off` disables the pass; `KICAD_FANOUT_PLANE_DROP=0/1`
  overrides either way (the recorded-manifest A/B switch). The per-net drop
  counts are in `JSON_SUMMARY.plane_drop`.

**After the LAST BGA/PGA fanout, run the decoupling-cap placement optimizer
ONCE (#130).** A fanout drops vias near the ball field; where a foreign-net via
lands under a decoupling cap placed at a ball, the via copper overlaps the
cap pad → a real `PAD-VIA` DRC violation at the clearance floor. The fix is
placement, so run `place_fanout_clearance.py` on the **fanned** board to
move those caps clear, each to the place that serves it best (near its pin, a pad
on a via of its net or under a ball of it, so that they share the via); what grazes
nothing stays. See "Step 1c" below for
the command. It's cheap, only touches caps near a BGA, and is a no-op when
nothing collides — but run it ONCE after ALL fanouts are done, before signal
routing, never once per BGA: two passes compound the displacement (see Step 1c
for the measurement). A cap it leaves in DRC with a BGA's fanout copper is not
left for a manual nudge: re-fan that BGA with the cap held, as `autoroute.py`
does (Step 1c, #1521).

Report to user:
- List of components that may need fanout
- Package type, pad count, and grid depth for each
- Recommended fanout tool

## Step 4: Check for Differential Pairs and Power Nets

Use `list_nets.py` to detect differential pairs and power/ground nets:

```bash
python3 py_router/list_nets.py path/to/file.kicad_pcb --diff-pairs --power
```

### Size the power nets: run `/analyze-power-nets` now, on every board

`list_nets.py --power` names the power and ground nets from their names and pin
types; it does not say how much current each one carries. Before Step 6 writes
the route step's `--power-nets` / `--power-nets-widths`, run `/analyze-power-nets`
on the board, whether or not its parts carry part numbers (read
`.claude/skills/analyze-power-nets/SKILL.md` and follow it inline). It classifies
the parts that source, sink and pass current, traces the power paths through the
board's connections, and recommends a width per net
(`get_power_net_recommendations`); those are the widths the route step carries.
**Name every supply the autorouter would**: `python3 -X utf8 py_router/autoroute.py
<board> /tmp/dry.kicad_pcb --dry-run` prints them in its `AUTOROUTE_ANALYSIS` line
(`supplies`, each with what told it, and `power_widths`), those no name tells
included, which `--power` does not list. The finishing command widens only what a
route step asked a width for, so a supply left out of `--power-nets` ships at the
signal track. **So does a net whose net class asks for a wider track than the Default
class** (a relay's contacts, a motor's windings, a memory's lines, those the bus step
laid as well): the same plan
names them too (`class_nets`, their widths in `power_widths`), and they go into
`--power-nets` at their class's width. **And so does what no supply's name covers and
carries its current all the same**: the line in front of a rail (terminal, fuse,
jumper, protection transistor) and the outputs of power stages (a heater's line, a
motor's phases). That plan lists what it can tell of them by the circuit and the
names (`supplies` "in series with ..", `outputs`); you find out by the datasheets,
name the load on each plug in `/analyze-power-nets`, and record both kinds
(`supply_line`, `power_output`, that skill's Step 7): every step takes what is on
record and asks no name. A net whose current is on record is routed at that current's
width by every step without being named in the call. Where a part has no part number or no datasheet answer, classify it and
estimate its current yourself, and say in the report which currents are estimates. A
power net the analysis could not trace gets the width its IPC-2221 table gives
for your estimate. Settle the widths here: changing them after the board is
routed means routing it again.

**The lines by which a chip reads a current** need nothing in the plan: every route
step lays them before all others, from the pads of the resistor they read, the two side
by side, and holds them in a `sense:` group, so that no load joins them later
([Current-Sense Lines](../../../docs/current-sense-lines.md)). It has to know which they are:
record them (`sensing`, Step 9 of `/analyze-power-nets`). Then read its lines, one a
resistor: `R12 at U7.8, 1: R12.1 to U7.8 9 mm, 0 via(s); .., 96 % side by side`. A resistor
that is not named there, or one with `no way from ..`, is a current read wrong: look why.

With explicit source and load pads and a millivolt budget on solid pours,
use `py_tools/trial_power_crossing.py --help` on the power-routed finalist
before routing a suspected signal crossing. A custom `zone_connection solid`
rule is compatible with already solid pours and pads. Other connection
overrides leave the result unresolved. Give each rail in the
`check_power_drop` loads file a `max_drop_mv`. Compare the direct and
alternate route reports, including the fill mesh and overloads, before
choosing a board. This estimate cannot certify physical power delivery.

### Whose rules does the project hold? (decide once, before the first chain; #1599)

The floors in the board's `.kicad_pro` / `.kicad_dru` (Board Setup >
Constraints, the net classes, the custom rules) are one of two things, and the
sizing advice in the rest of this skill depends on which. **Do not infer it
from the numbers.** Take it from the user's own words or the design brief's
free-text `product` fields when either says it; otherwise ask the user ONCE,
with the plan, before the first chain, and state the answer at the top of the
plan report. When nobody can be asked (an unattended stress or corpus run, a
recorded replay), the answer is "aspirational", which is how every recorded
manifest routes.

- **Aspirational stock rules** (a corpus or stress board, a stock template
  nobody tuned, a human layout that itself routes under its own classes:
  zynq's reference violates its 0.2 class 499 times, routed at about 0.1).
  The defaults stand: `--escalation fab` (a failing net may descend below the
  board's own minimums, down to the fab tier floor) and the DRC-settings
  writeback on (the output project's floors are lowered to the copper routed,
  so KiCad grades the board at the floor it ships with). The fab-floor advice
  below ("Route signals at the FAB floor by default", Step 2c item 1, the
  fanout retry at the manufacturing floor) is for these boards. Report the
  floors the run lowered: route.py's end-of-run `Design rules [...]` line, and
  `check_complete.py`'s verdict reason, which DISCLOSES (without counting it
  against the verdict) each floor the project declared before the first
  writeback (its recorded `fab_floor_origin`) that copper now sits below,
  with a count of the objects below it.
- **The user's own product rules** (the floors are what their fab or their
  spec allows). The board's minimums ARE the floor, and nothing goes below
  them by default:
  - `--escalation board`, and no `--clearance-ceiling`, on every step that takes it
    (`route.py`, `route_diff.py`, `route_planes.py`, `bga_fanout.py`,
    `qfn_fanout.py`, `awx/route_bus.py`, and `repair_planes.py` if it runs). The
    step then keeps the board's own rules, all of them
    (docs/configuration.md, "The board's own rules"): every size is raised to what
    KiCad grades the board at (clearance to the larger of net class and
    `min_clearance`, the rest to `rules.min_*`, KiCad's factory value for one the
    project leaves out) and the step says so; a net may be narrowed down to those
    minimums and no further, and at no smaller clearance; copper keeps
    `min_hole_clearance` from every other net's hole; and the output ships the
    input's project as authored. A net that cannot complete so stays open and is named
    with the rule (`The board's own rules held (...)`, `held_open` in
    `JSON_SUMMARY.design_rules`). `--escalation off` instead when no size may move at
    all: a net that cannot complete at the requested geometry fails and is reported
    (only a wide power/impedance net may neck, for at most 2 mm at a pad entry); it
    keeps the hole distance too, but draws a size asked for below a minimum as asked.
  - `--no-fix-drc-settings` on `place_fanout_clearance.py`, which takes no
    `--escalation`: with `--clearance` omitted it keeps the board's own rules the same
    way. The routing steps need the flag only with `--escalation off`. (GUI: the Route
    tab's Escalation choice `board`, which leaves the board's settings alone by itself.)
  - Request no size below the minimum that binds the net. `--track-width`,
    `--via-size` / `--via-drill` come from the Board Setup constraints that
    `list_nets.py --design-rules` prints, not from the fab floor. The
    project's own `.kicad_dru` may relax one of them for named nets (a
    smaller via ring on two RF nets, say); `--design-rules` lists such rules
    under the Board Constraints ("Rules in ... that RELAX a Board
    Constraint"), with the condition each binds, and under them "Nets with a
    relaxed via rule", the nets each via-size rule binds. Give those nets a step of
    their own, `--nets <those nets> --via-size V --via-drill D`: an explicit
    size applies to every net of its step, so a net the rule does not cover
    ships below the board minimum (`check_drc`: VIA-ANNULAR). A rule marked
    "bound by POSITION: inside the courtyard of U1 only" (`A.insideCourtyard('U1')`)
    allows the smaller via only where it overlaps U1's courtyard: use it for
    that part's under-pad escape (its fanout step), not for the nets' whole
    route, whose vias elsewhere are held to the board minimum. `check_drc`
    grades such a rule's tracks, pads and clearances by position as well
    (#1832), and every routing step routes a `clearance` / `track_width` rule
    whose condition is courtyard predicates alone by position too: inside that
    courtyard its copper is spaced at the rule's clearance and drawn inside the
    rule's width window, with no flag (the step names the rule as routed to).
    No step applies a via-size rule of that kind. A rule marked
    "condition not read" may relax: check its condition by hand. Leave
    `--clearance` / `--clearance-ceiling` (and the cap pass's `--clearance`)
    OMITTED so each class routes at its own clearance, as the project grades
    it; leave `--hole-to-hole-clearance` / `--board-edge-clearance` omitted
    too (they then read the board's own).
  - **While nets stay open at the class's sizes, route at the least the rules allow**:
    first once from the best board you have, which routes only what is still open, and,
    if a net stays open, the whole signal step again from the board it started on. Ship
    the best of these boards, of two alike the first. `--clearance` as before, `--track-width` at
    `min_track_width`, `--via-size` / `--via-drill` at `min_via_diameter` /
    `min_through_hole_diameter` with a ring of `min_via_annular_width`
    (`autoroute.py --board-rules` does so by itself, its `route_least_on` and
    `route_least` passes). **Where such finer sizes follow, give the first signal step
    `KICAD_PLAN_LEAVES=0.1`** in its environment, as `autoroute.py` does: where its plan
    leaves more than a tenth of the nets, or more than twelve, without a route at the class's sizes (`left_to_finer`
    in its `JSON_SUMMARY`), it lays what the plan has and asks once for the others, and you
    go on from its board at the least sizes at once, with no second pass at the class's.
    Its rescues took three to ten times as long as its plan there, for nets that were
    asked for again at the finer sizes anyway. In the same passes let the supplies give way: one that got
    its 0.3 mm only because nothing says more about it goes to the signals' width in
    `--power-nets-widths`, also where the class's sizes are the least already: there
    one more pass from the best board on is enough, with `--layers` and costs as its
    second pass has them (`route_narrow_on`). The finishing command widens it again where there is room. The class
    says what the board is drawn with, not what is forbidden, and a step narrows only the
    net that fails: beside a row of pins 0.5 mm apart the class vias of the neighbours are
    what shuts it in. Say which of the boards you kept: the whole step at the least sizes
    has thin signals all over, the pass from the best board only where a net needed them.
  - A rule with an `annular_width` constraint prints `.kicad_dru rule '<name>':
    NOT honoured (annular_width ...)` at the start of a routing step, whatever
    the vias are: a step that was given no via size holds it, an explicit
    `--via-size` and a descent need not, so the line is a disclosure that
    no chain removes. Whether the vias meet it is the line `route.py` and
    `route_diff.py` print when they end, `.kicad_dru rule '<name>'
    (annular_width min X mm): this step's N via(s) it binds meet it` or
    `... K BELOW it` (`JSON_SUMMARY.design_rules.annular_rules`; `via_diameter`
    and `hole_size` rules likewise, in `via_rules`), and `check_drc` for the
    whole board. A via below a rule ships only when nothing else connected the
    net, so read a `BELOW it` as a place to look, not a run to fail.
  - A fan-out names the rules it does not hold as it ENDS, of the copper it laid
    (`NOT honoured`, with how many tracks and vias); it names no rule that binds
    none of it. Read those lines before the route step: a track ban or a region
    its escapes only cross is not kept by a fan-out, though `route.py` keeps it.
  - A net a rule allows no via (`disallow via`, `via_count (max 0)`) gets none
    from any step, with no flag. One that cannot be joined so stays open, and
    the step names the rule for it (`held: ... open net(s) may have no via`,
    `design_rules.held_open`): report the net with its rule, and do not route it
    again at other sizes. The bus step leaves such a net to the route step.
  - A `track_width` minimum of the rules file binds each layer at its own (a fab
    template: 0.127 mm outside, 0.09 inside). Pass as `--track-width`, to the
    pair step too, the least minimum of the layers the signals take, not of an
    inner plane: on a 4-layer board with its planes inside, the outer layers'.
    Below it no pair couples (`none narrower is allowed`). `autoroute.py` does
    the same (`custom_rule_floors`).
  - A clearance rule between two kinds of copper (`A.isPlated() && B.Type ==
    'track'`, `A.Type == 'track' && B.Type == A.Type`) is held by every step
    with no flag, each kind at its own distance: leave `--clearance` where it is.
  - A rule with a `hole_clearance` constraint (fab templates carry several)
    is routed to by the route step, which prints `.kicad_dru rule '<name>':
    hole_clearance min X mm: routed tracks and vias are kept that far ...`.
    One whose condition the tools do not read prints `NOT honoured` the same
    way as above and binds nothing; `check_drc` grades the board against
    every one.
  - An `edge_clearance` rule holds every step's tracks and vias with no flag
    (`edge_rules` in `JSON_SUMMARY`), but not the escapes of `bga_fanout.py` and
    of the QFN lattice, which keep the board's own minimum and name a rule that
    asks more. Its `(layer ...)` clause scopes only a zone's gap: KiCad applies
    `(layer inner)` to an F.Cu track too.
  - **A pair class the project SOLVED** (its own `diff_pair_width` /
    `diff_pair_gap` from a fab or field solver, not the stock 0.2 / 0.25):
    its pairs are laid at the class's geometry where it fits, whatever
    `--track-width` and `--diff-pair-gap` the call gives, which size the pairs of
    the Default class (`docs/differential-pairs.md`, "Sizes That a Net Class
    States"); the run names those it did not fit. Omit the two flags where the
    user's own rules are to size those too. Each pair is graded at the gap KiCad
    grades it at (a `.kicad_dru`
    rule binding the pair, else the class gap, floored at the board minimum;
    #1630). `--impedance` would replace the class width with this tool's
    closed-form solve at that gap, which can differ from the project's own
    solver by several percent: pass it only when the user wants this tool's
    width, and say so. To keep the class geometry AND have the ohms graded,
    pass `--impedance <target> --impedance-declare-only`: the target is
    recorded (`declare_only`) and no copper changes, now or in a later step,
    and `check_impedance.py` (and `board_score`'s disclosure) then reads the
    shipped pair against it and names a pair more than 10% off.
  - Every descent is a DECISION for the user, not one the run makes. Each one
    is a `design_rules` row in the step's `JSON_SUMMARY` (net, kind,
    requested, delivered, site) and in the `Design rules [...]` line; report
    them per net class and kind, with what each bought (the nets the same step
    leaves open at `--escalation off`), and keep one only when the user agrees.
    `--strict-sizes` makes any descent fail the step (exit 3).
  - At the end, `check_complete.py <routed> --authored-from <input board>`
    measures the copper against the floors the input project declared and
    names every size floor broken, with a count of the tracks, vias or holes
    below it (verdict UNSOUND). On these rules this form gates DONE ("Stop
    conditions"); with the flags above it should read nothing relaxed.
  - KiCad has the last word, by the project the board came with:
    `python3 -X utf8 py_router/closing_grade.py <routed> --given <input board>` (the
    finishing command prints the same). On these rules it must read `finds no error of
    the route's making`, or name only the three kinds that docs/configuration.md, "The
    board's own rules", lists. Then tell the user what the rules cost: the nets left
    open, each with the rule that held it, and ask whether that rule may give.

### Read the board's design rules and pass them to the CLI

With a size flag omitted, the router takes the board's **Default net class**
from the sibling `.kicad_pro` (clearance, track width, via; else 0.25 / 0.3 /
0.5-0.3) and the board's own `min_hole_to_hole` / `min_copper_edge_clearance`.
It does not route at the board's DRC floor or the fab floor: the net class is
a drawing default, often WIDER than either, which can box pads in so nets fail
with "no rippable blockers", and its via is too big for fine-pitch escape.
Read the board's real rules and pass them explicitly:

```bash
python3 py_router/list_nets.py path/to/file.kicad_pcb --design-rules
```

**KiCad has TWO tiers of rules, and DRC only enforces one of them — this matters
for fine-pitch boards (#111/#115):**

- **Net-class values** (`clearance`, `track_width`, `via_diameter`, `via_drill`):
  these are the size new objects are *drawn at*. Of these, only **clearance** is
  a DRC-enforced minimum. `track_width` and `via_diameter`/`drill` are **not** DRC
  floors — they are just defaults, so a board can (and the human originals do) use
  a **smaller** via/track than the net-class nominal and still pass DRC. The
  router honours a non-Default class's `track_width` and discloses copper that
  ships under it (`design_rules`, "class-width copper shipped under width"), but
  no DONE grader holds a board to it. **A width you REQUIRE of a net is a
  request, not a class value:** `--power-nets` / `--power-nets-widths` records
  it in the output's `kicad_routing_tools` records, and `board_score` measures
  it with no flag and reports copper under it (`net_widths.requested_under`)
  without counting it. A width the board MUST have goes in
  `board_score --net-min-widths`, which grades it.
- **Board Constraints** (`min_clearance`, `min_track_width`, `min_via_diameter`,
  `min_hole_to_hole`, `min_through_hole_diameter`): **these are the actual DRC
  floors.** `--design-rules` reads them from `design_settings.rules` and combines
  them with the JLCPCB fab minimum (backstop when a Constraint is 0/unset — e.g.
  `min_clearance` is frequently 0) into a single **manufacturing floor**.

The list below is written for **aspirational rules** (the decision above).
On the **user's own rules**, read every "fab floor" in it as the board's own
Board Setup minimum, leave the clearance flags omitted, and carry
`--escalation board` (or `off` with `--no-fix-drc-settings`) on every step:
nothing here licenses going below the board's minimums on such a board.

Use the printed flags as-is:

- **Routing** (`route.py`, `qfn_fanout.py`, `bga_fanout.py`, `route_planes.py`):
  `--clearance` from the **Default class** (on the routing steps of a chain,
  spell it `--clearance-ceiling <value>`: a bare `--clearance` sets only the
  Default class for that run, and on a project an earlier step lowered it routes
  WIDER than the chain's floor — see the manufacturing-constraints table under
  Advanced Routing Parameters, #530), but **`--via-size`/`--via-drill`
  from the working floor**, NOT the net-class `via_diameter`. Emitting the net-class
  via everywhere is #115 — it's a max-like default, far too big for fine-pitch
  escape (e.g. a 0.4 mm QFN/BGA needs the small working via the original used).
  For `--track-width`, the net-class value is only a starting point and is *not* a
  hard minimum: on dense/congested boards route ordinary signals at the **fab
  physical floor** instead (thinner is both more complete and faster — see "Route
  signals at the FAB floor by default" in Diagnose and Retry). Keep the net-class
  width only for **current-carrying nets** (`--power-nets`).
  **Do NOT keep the net-class gap/width for impedance-controlled (diff-pair) nets**
  (unless the project solved that class itself -- see "A pair class the project
  SOLVED" under the user's own product rules) —
  the stock net class is usually wide (`diff_pair_gap` 0.25 / width 0.2 mm), and a
  fat pair is a wider bundle that gets dropped on congested boards (measured:
  a 4-layer FPGA corpus board routes all 13 of its pairs at `--diff-pair-gap 0.1` but loses 2 at
  0.25). Per `/find-high-speed-nets`, route those at the **fab floor for gap and
  clearance (~0.1 mm)** while keeping `--impedance` for the width (the router
  computes it from the stackup and clamps it to the floor). `route_diff.py` then
  lowers the Default net class's `clearance` to the one it routed at. It does not
  write the class's `diff_pair_gap` / `diff_pair_width` (#842), so the `.kicad_pro`
  still reads the wide gap: every later `route_diff.py` call passes
  `--diff-pair-gap` itself.
- **Diff-pair sizing default + shrink-to-succeed.** Default `route_diff.py` to
  **`--track-width 0.1` and `--diff-pair-gap 0.1`** (the fab floor) — a thin, tight
  bundle routes on congested boards where a fat pair is dropped. A pair whose net
  class states a width and gap of its own is laid at those afterwards, where they
  fit, whatever these two say. If the interface
  is impedance-controlled, ALSO pass `--impedance <ohms>`: the router derives the
  width from the stackup and clamps it to the floor, so the target impedance is
  **maintained** while the geometry stays as small as it can. **When a pair fails
  or falls back** — `route_diff.py`'s `JSON_SUMMARY` lists it in `failed_diff_pairs`,
  `single_ended_diff_pairs`, `partial_diff_pairs` (coupled, but the member audit
  found member pads left open) or `uncoupled_diff_pairs` (#1303: routed, but the
  copper it ships is not coupled -- members on separate layers, apart wider than
  the gap, or coupled over less than one pitch or 10% of the pair's length; route_diff reads this off the board, not off its own result, and protects
  such a pair only while its members still run alongside within 1 mm
  (`pair_reports[].protected`, #1361), so a retry may rip the rest), or DRC shows an
  intra-pair / via-via graze — first read its `pair_reports[].failure_reason`:
  a polarity or graze code has a fix of its own, and `/diagnose-routing-failures`
  maps every code. For a pair the geometry crowds out, re-run
  the failing pairs with **smaller track width, smaller gap, AND smaller vias**
  (`--via-size`/`--via-drill` toward the fab via floor). A tighter track+gap fits a
  narrower channel, and smaller vias fit a tight pad pitch (measured: lumenpnp
  USB_D's two 0.5 mm vias collide by 0.1 mm at the connector pitch — a smaller via
  clears it). Step **toward, never below**, the fab floors (the board's own
  minimums on the user's own rules), and keep `--impedance`
  so the ohms target is held as the geometry shrinks.

  **Necking is floored at the FAB minimum, not at your spec width.** When the
  diff engine has to neck a pair to clear a graze it does so silently
  (`_neck_pair_partner_grazes` in `py_router/diff_pair_routing.py`, floored by
  `_fab_track_floor`) and the summary still reports the pair routed. So a pair
  whose width is a HARD requirement — a spec'd 0.8 mm USB geometry, say — is
  protected down to the fab floor and no further, and there is no flag that
  states the spec: `--track-width-floor` was removed in 53a5a16e and
  `route_diff.py` never carried it. Measure the emitted copper after the call,
  and carry the requirement in `board_score.py --net-min-widths` so it reaches
  `blocking`:

  ```python
  from collections import Counter
  import sys
  sys.path.insert(0, "py_router")
  from kicad_parser import parse_kicad_pcb
  pcb = parse_kicad_pcb('out.kicad_pcb')
  print(Counter(round(s.width, 4) for s in pcb.segments
                if pcb.nets[s.net_id].name.startswith('USB_')))
  ```

- **Escape clearance — trigger on dropped balls, not pitch (issue #122):** the
  inter-ball channel is too narrow to fit a track at the net-class clearance on
  more BGAs than just "fine-pitch" ones. Even an **0.8 mm-pitch** BGA drops balls
  at `--clearance 0.2` (the ~0.45 mm gap between 0.35 mm balls can't fit a 0.2 mm
  track at 0.2 mm clearance) — the same board escapes **all** balls at the 0.1 mm
  floor. So don't gate on pitch: gate on whether balls actually dropped.
  `bga_fanout.py` and `qfn_fanout.py` both end with a `JSON_SUMMARY: {...}` line
  giving `requested`/`escaped`/`failed`/`unescaped_nets` (a net with one pad on the
  whole board -- an NC pin -- is skipped by both and counted in `skipped_nc`, never
  in `requested`; #122, #1342). A net counts in `failed`/`unescaped_nets` only
  while one of its balls/pads has NO escape copper: a multi-ball rail whose one
  given-up escape's ball is still served (another route, a strap, a via) has
  escaped. `had_their_way` (`qfn_fanout.py`) is how many of the `escaped` it laid
  nothing for, their pins having their way on the board already: equal to
  `escaped`, the part needed no fanout. `qfn_fanout.py` lists escaped nets it flagged -- chiefly stub tips that
  end too close to a neighbour's (its `endpoint pairs too close` WARNING) -- as
  `flagged_escaped_nets`, not as failures. `requested` counts only the pads a
  `--nets` pattern SELECTED, so also read `unmatched` (#1641): one entry per
  pattern that selected no pad on the part, with its `reason` --
  `not_on_part`, `single_pad`, `unconnected` or
  `no_such_net`. `failed == 0` with a non-empty `unmatched` is not a clean
  fanout of that net. A QFN stub run with `--nets` via-drops the interior
  pads its filter selects (#1717); one it cannot place fails its net and is
  named in `skipped_interior` (`"U1.34"`) -- retry with a smaller
  `--via-size`/`--via-drill`, or `--allow-via-in-pad`. A QFN run also counts
  PADS (#1804, #1834; the surface fan's and the via-drop's together):
  `pads_requested`, `pads_escaped`, `pads_already_served`, `vias_placed`, and
  the pads it could not place in `dropped_pads` (`"U1.57"`). A pad that
  already has its escape (its via, or a stub out past the part's pads) is
  skipped, so re-running the step on its own output retries only the dropped
  pads and lays no second stub. `power_stubs_at_width`
  (#1743) names each escape stub drawn at `--width` on a net that reads as
  power or ground (`pad`, `net`, `width`, `escape`, `why`): for a `surface`
  one, pass the route step's `--power-nets`/`--power-nets-widths` to the
  fanout too; a `via-drop` stub stays at `--width` either way (`route.py`
  keeps fanout copper as it finds it), so say so in the report. A `--nets` list none of whose patterns names a net on
  the board is refused (exit 2, no board written), as `route.py` refuses one,
  and a net name is matched literally (`--nets 'D[3]'` selects the bus member
  `D[3]`, not `D3`). **After every fanout, parse it;
  if `failed > 0` (escaped < requested), re-run the fanout with `--clearance` at
  the manufacturing floor**, and `--clearance-ceiling` at it too: both fanouts
  keep and honour the other net classes otherwise, so a bare `--clearance` does
  not lower the class a dropped ball sits in (#1529) (never below it — the floor is the rule the human
  board passes DRC against, so tightening board-wide is manufacturable and needs
  no rule-area settings). That retry is for aspirational rules: on the user's
  own rules a ceiling says that the net classes do not count, and the board's
  own project grades its copper as clearance violations, so it is a
  descent to put to the user (Whose rules, above). If still short, also try the smaller **fine-pitch escape
  via** (below) and/or a narrower `--track-width` toward the floor. Do not proceed
  to signal routing with `failed > 0` unexpected — those balls are dropped from the
  output and will fail later as "no rippable blockers".
- **Also check `drc_grazes` (even when `failed == 0`).** The summary's
  `drc_grazes` (graded at the floor the fanout writes back: its `--clearance`, or
  for `qfn_fanout` the lowest rung a pad escalated to, #1328, and the net
  classes the output project is written with, #1529) reports sub-clearance grazes the
  escape left in the output: `via_segment` / `pad_via` are the #130 classes (an
  escape via too close to a foreign track or pad), `segment_segment` is the #179
  class (two escape **stubs** grazing — typically those of two adjacent pads
  of a tight-pitch diff pair, e.g. 0.4 mm-pitch QFN),
  `segment_crossing` is two tracks of different nets crossing on one layer (a
  short no size step clears: report it as a fanout defect), `other` is every
  remaining row, and `total` is all of them. Every class counts only violations that copper THIS
  fanout laid takes part in (`scope`): an earlier step's grazes are not this
  step's to fix, and a re-run of this fanout cannot clear them. For
  `bga_fanout`, `deferred_to_decap` counts the rows of `total` on a part
  `place_fanout_clearance.py` (Step 1c) moves (`deferred_parts`): the fanout
  lays copper on such parts on purpose and that step clears them, so leave
  those to it and judge a re-run by the rest. A *successful*
  fanout (every ball/pad escaped) can still leave many of these — they're not
  caught by `failed`. **If any
  `drc_grazes` class > 0 and there is headroom above the fab floor, re-run the
  fanout stepping toward — never below — the floor:**
  - `via_segment` / `pad_via` (#130): smaller **`--via-size` / `--via-drill`**
    (and/or a thinner `--track-width`). When `bga_fanout`'s summary has an
    `escape_budget`, the via, track and clearance do not fit the half-pitch: its
    `can_take_effect` lists only what clears the fab floor (#1685), which at the
    floor via on 0.5 mm pitch is `--escape-method dogbone` alone.
  - `segment_segment` (#179): thinner **`--width`** — the escape stubs carry the
    track width, so narrowing them widens the gap between the two converging
    diagonals. Step down toward the fab-floor track (e.g. 0.15 → 0.13 → 0.10 mm)
    until `segment_segment == 0`; all pads still escape (`failed` stays 0).
    (Measured on a dense QFN corpus board: 3 grazes at `--width 0.15`/`0.13`, 0 at `0.10`.)

  These grazes are typically a uniform ~1-grid-cell shortfall, so even one size step
  down usually clears them all; shrinking the via also relieves escape congestion.
  (For *via-over-pad* grazes where a decoupling cap/resistor sits on a via,
  `place_fanout_clearance.py` (Step 1c) is the better fix — it moves the part;
  smaller vias/thinner tracks help the via-over-track and stub-over-stub classes.)
- **Fine-pitch escape VIA (4+ layer):** the 0.45 mm standard via can't dog-bone /
  via-in-pad sub-~0.5 mm-pitch BGA/QFN balls. For *those parts only*, pass the
  smaller **fine-pitch escape via** that `--design-rules` prints (`fine-pitch
  escape via <d>/<drill>`, e.g. `0.30/0.15` — JLC "advanced", small extra cost)
  as `--via-size`/`--via-drill` to that part's `bga_fanout.py` / `qfn_fanout.py`
  and to `route_diff.py` when it launches from that part's escaped stubs. (The
  in-run plane finalize taps at the ROUTE step's via — fine-pitch plane balls
  under such parts should already carry fanout-time plane-drop vias, #424; if
  the finalize still reports them unconnected, re-run the route step with this
  smaller via.) Keep the **standard** working via for
  general `route.py` routing and the bulk `route_planes.py` pour — the advanced
  via is escape-only, not a board-wide default (issues #99/#122). A route-wide
  advanced via is a recipe's deliberate choice, not that default: Step 2c's
  bundle was screened with it, and the congestion escalation ("Route signals at
  the FAB floor by default") passes a floor via on the whole signal step. The
  "use ONLY" that `--design-rules` prints beside the escape via is this default;
  it does not limit those two.
- **Non-Default classes:** no separate pass is needed for their clearance.
  `route.py` / `route_diff.py` / the plane scripts auto-read every net's class
  clearance from the `.kicad_pro` and price each pair at `max(classA, classB)`,
  as KiCad grades it (`--net-clearances FILE` replaces the map with a JSON file's values,
  `--clearance-ceiling` caps the Default class and those that ask no more). **A class
  that asks MORE clearance than the board's ordinary nets keeps it through the whole
  chain**, ceiling or not: a high voltage, a power input, an antenna feed. (What the
  ordinary nets are asked is the Default class's clearance, or what more than half of the
  nets to be routed are asked by their classes, where that is more; from a tenth over it
  on a class asks more.) Every step
  names it, the pours stand off by it, and the project keeps it. Where a net stays open for
  that distance, its own or that of a net beside its way, a few places must not cost a whole
  rung. After the passes at the first sizes, in this order, each from the best board so far:
  one pass at the next finer size, the class kept; one pass at the board's own sizes with
  those nets alone nearer, `route.py` with `--net-clearances FILE`, a JSON map of them to the
  step's own clearance and of every other net of such a class to its class's, and with
  `--keep-away 'NET:*:MM'` for each of them, MM what its class asks: without that price the
  step comes nearer all along its way, and draws other nets' tracks nearer too, where one
  gap needed it; the finer size
  for the whole board; from the best board at that finer size with those nets nearer that `whose_distance`
  names there; and only where it names none, or with the whole board laid anew, every net of such a class at the step's clearance, priced alike.
  Supplies laid into their pours after such a pass keep the classes' distance, and only one
  that finds no way so comes nearer.
  `autoroute.py` does it so (`route_nearer`, `route_classes`; `ways_on.whose_distance` names
  the nets), and with `--finish` it does so on a board you have routed yourself. Name each
  such net in your report with how near it comes and beside what. Widths: with `--track-width` omitted
  each net routes at its own class width, but an explicit `--track-width`
  applies to every net, so carry a class that needs a wider track (current,
  impedance) through `--power-nets`/`--power-nets-widths` or `--impedance`.
- **A net at a high voltage** (over 30 V against the nets beside it) has to stand farther off than the floor. Where the board's classes
  do not say so, put it on record from the datasheets (`high_voltage`, docs/circuit-record.md: `nets`, `volts`, or `none`), and before the first step run
  `python3 py_router/high_voltage.py board.kicad_pcb` on the board the chain starts from: it writes the net class and the
  rules in the `.kicad_dru` that every later step, the plugin and KiCad read (docs/power-nets.md, "A high voltage"), and it finds by itself what a relay, a triac, a fuse or a
  rectifier leads the voltage on to. `autoroute.py` does the same by itself, by the
  record or else by names such as `+45V` or `AC_L_IN`. A net called `HV` it can only name, unless a capacitor or a fuse on it says its volts: which nets those are and at how many volts, YOU decide,
  from the circuit and the datasheets, and put on record. The user's own product rules (`--escalation board`) keep their own classes: do not run it there.
- **Diff pairs:** default `--track-width 0.1 --diff-pair-gap 0.1` for `route_diff.py`
  (NOT the wide net-class values), plus `--impedance` when the interface is
  impedance-controlled; shrink track/gap/via further toward the fab floor for any
  pair that fails or grazes (see "Diff-pair sizing default + shrink-to-succeed").
  **Never set `--diff-pair-gap` below the same command's `--clearance`** — KiCad
  grades the pair's P↔N coupling as a plain clearance violation, so `route_diff`
  floors the gap up to clearance (#441). Set the two equal (both at the fab floor).
  The exceptions are the board's own: a class whose `diff_pair_gap` is below its
  clearance (KiCad's implicit "(diff pair)" rule, #1542), a `.kicad_dru`
  coupled-pair rule (#1293) or a class-scoped rule binding the pair (#1526) sets
  P↔N lower, and `route_diff` builds the pair at that value on its own.

**Verification (DRC/connectivity) grades at the manufacturing floor**, not the
inflated net-class clearance — that is the same rule the human original passes, so
it's the honest delta. The routing/plane/fanout steps now **record the smallest
clearance any step actually used** (route_planes, route.py's plane finalize, and the
single-ended multipoint taps auto-step the fine-pitch tap clearance DOWN toward the
fab floor as the geometry demands) into the output `.kicad_pro` DRC floor and into
`JSON_SUMMARY` (`min_clearance_used`). `check_drc.py` **auto-grades at that
`.kicad_pro` clearance when `-c` is omitted**, so a bare `check_drc.py board.kicad_pcb`
already grades at the true routed floor. Passing `--clearance <floor>` still works
to TIGHTEN the grade — it is a FLOOR, `max(-c, classA, classB)`, not an
override, so a value at or below the board's netclasses changes nothing.
See Step 6.

**`check_drc.py -c` is NOT `route.py --clearance`.** On route.py the flag is the
**Default net class's clearance for the run** (#530): nets in other classes route
at their own class clearance, pairwise `max` as KiCad's DRC does, and the old
capping reading (`min(its class, --clearance)`, clamping the project's
classes down too) is the explicit `--clearance-ceiling`, for the classes that ask no
more than the board's ordinary nets. On `check_drc` it is only the **global fallback**, and a netclass
override still wins — the tool prints `Required clearance: 0.1600mm
(local/netclass override; global 0.1500mm)` and grades at 0.16 no matter what
`-c` says. Measured on one board: 7 violations at `-c 0.16`, the same 7 at
`-c 0.15`, the same 7 at `-c 0.149`. If you expected a looser `-c` to clear
class-driven violations, it will not; change the class, or use
`--clearance-margin` (default 0.05) to filter grid-quantisation noise — and when
you use it, quote the unfiltered count beside the filtered one. The count KiCad
reports is `--clearance-margin-mm 0.0005` (KiCad's own 500 nm on every class;
a fraction matches it on one class only, #1594). A default run that accepted
such shortfalls says so on an `Accepted within the tolerance: N ...` line
(JSON `within_margin`, #1803): quote that count too.

Only fall back to tool defaults when neither net classes nor Constraints are found
(`--design-rules` then prints the JLCPCB fab floor for the board's layer count).

This will output:
- Differential pairs detected (the board's record, names, names and pins)
- Ground nets with pad counts
- Power nets with pad counts

If it lists nets that are **named as a pair, but none**, tell the user which and why: every
step routes them as single lines (the autorouter does the same, and says so). To have two of
them laid as a pair after all, name both in `route_diff.py --nets`, or put the board's pairs
on record (`/identify-diff-pairs`).

If differential pairs are found:
- List each P/N pair
- Note that `route_diff.py` should be used for these
- Explain that diff pairs maintain consistent spacing and length matching
- **If a pair's pads are on a BGA/PGA being fanned out, escape it with
  `bga_fanout.py` too**: the step finds the part's pairs, as every step tells them,
  and leads P and N out side by side on one layer, the balls' own where the
  gaps hold a track. Give it the pair step's gap (`--diff-pair-gap <gap>`), and what
  the pair step's tracks are wider than its own on top of that, as `autoroute.py` does; `--diff-pairs "<patterns>"` takes only some of them. Don't
  exclude the pair from fanout and hand it to `route_diff.py`: it can't launch from the
  deep balls ("no valid position at any setback"). `route_diff.py` then
  connects the escaped stubs — **but on a 4+ layer board you must pass those
  inner layers to `route_diff.py` via `--layers` too** (it defaults to F.Cu
  B.Cu, so an inner-layer escaped stub is otherwise unreachable and the pair is
  silently dropped — issue #116). Pairs not on an array package don't need fanout.

> **Which nets are pairs is yours to settle, not the names'.** Names miss pairs (the four of a
> network plug called `SIG1` to `SIG8`) and take others for one (`OUT+` / `OUT-` of a motor's
> driver, which then runs at a tenth of a millimetre). Go through the list against the circuit;
> where it is wrong or short, and on every board with high-speed ICs (PHYs, SerDes, USB, FPGA
> transceivers), run `/identify-diff-pairs`: it looks in the datasheets and puts the board's
> pairs on record, and every step takes exactly those. The autorouter by itself has the names.

**Polarity-swap policy (#279).** `route_diff.py` can resolve a P/N polarity mismatch by
swapping the target pads' net assignments — but a swap physically cross-connects one
device's P pin to the other's N pin, and is only harmless when an endpoint can compensate.
Swaps are **denied by default**; grant them per pair with `--polarity-swap-nets <patterns>`.
Before emitting the route_diff command, classify each pair's electrical endpoints (walk
through series AC caps/resistors to the real device):

- **Allow** pairs with an FPGA/CPLD generic-I/O endpoint (pin functions are reassigned in
  gateware — look for paired `IO_LxxP/N`-style pinfunctions on Xilinx/Lattice/Altera/Gowin
  parts), and protocol-tolerant links (PCIe lanes, SerDes with polarity-invert, 1000BASE-T).
- **Deny** USB `D+/D-`, MIPI, TMDS/HDMI/DP, CAN, RS-485/422, DDR `CK/DQS`, clock/analog
  inputs to fixed-function parts, anything reaching a connector or unknown part, and any
  pair whose nets carry an asymmetric attachment (e.g. a single-sided pull-up) — it stays
  on its net and would land on the wrong physical wire. MCUs/SoCs do NOT count as
  programmable (their diff functions are fixed silicon). **When in doubt, deny** — a
  skipped pair beats a dead interface. `/identify-diff-pairs` reports a per-pair
  `polarity_swappable` verdict from datasheet pin functions for the ambiguous cases.

Pass the resulting allowlist, e.g. `--polarity-swap-nets '/fpga/IO_*'` (use `'*'` only when
every pair classifies swappable). Applied swaps are listed in `polarity_swapped_pairs` —
when they happen, the schematic sync step below applies (see "Schematic Synchronization
After Swaps"). Pairs that *wanted* a swap but were denied are listed in
`polarity_swap_denied_pairs` — surface these to the user (they routed via the
opposite-side flip, or every allowed candidate failed where the swap, probed and not
shipped, would have coupled them: then the hybrid escape with uncoupled terminal legs, or a
single-ended follow-up, and a manual pin swap in the schematic may be the fix). A denied
pair is never listed for a swap that would not have routed either (#1802): it reads
`polarity-mismatch`. The log's `Polarity mismatch not resolved
by any coupled candidate:` block names each candidate tried and why it failed.

**Far-apart terminal pads → single-ended follow-up (issue #121).** A "diff pair"
sometimes has pads that aren't a coupled connection — e.g. a P and an N test point
several mm apart, or a logical pair daisy-chained through spread-out parts. If the
coupled chain can't be routed, `route_diff.py` peels those far-apart pads off the
chain (routing the genuinely-coupled terminals as a pair) and lists the affected
nets under `single_ended_followup_nets` in its `JSON_SUMMARY`. That field holds
**every** net the step left single-ended, so read why in
`single_ended_followup_reasons` ({net: reason}, #1764) before acting on it:
`peeled-terminals` (these peeled pads) and `electrically-short` are left
single-ended **by design**; any other reason (`coupled-route-failed`,
`no-escape-path`, ...) is a pair whose coupled route FAILED, which the pair gate
below sends back to `route_diff`, never to `route.py` (that de-pairs it, #1399).
The log's "left single-ended by this pair step" block, printed after the step's
own single-ended fallback, groups the nets the same way and says which are still
open. The by-design pads are **not** dropped — the **Signal Routing** step
(`route.py --nets "*"`) connects them P→P / N→N along with every other unrouted
net, since they remain unrouted after the diff-pair step. So: **do not exclude
the diff-pair nets from the signal-routing step's net selection** — that step is
what finishes the peeled pads. If you scope the signal step to specific nets
instead of `"*"`, add the by-design `single_ended_followup_nets` to it explicitly.

### Check for DDR/High-Speed Memory Signals

Look for DDR signal patterns in the net list that may need length matching:
- Data signals: DQ0-DQ63
- Strobes: DQS, DQM, DM
- Clocks: CLK, CK

If DDR signals detected:
- The finishing command (`autoroute.py --finish`, the plan's last) matches them by the
  time a signal takes: each byte to its strobe within 10 ps, the addresses to the clock
  within 25, and inside the board's own `.kicad_dru` length and skew rules where it has any. No route
  step needs a flag for it. `--length-match-group auto` in the route step is for a match
  the user asked for there
- DQ0-7 + DQS0 (+ DM0 or LPDDR's DMI0) form byte lane 0, DQ8-15 + DQS1 form byte lane 1,
  etc.; address/command/clock form `command_address`. Each DRAM interface
  (prefix, and `_A`/`_B` channel) gets its own lanes, so two channels' lanes
  are never matched to each other
- `auto` groups only the step's own `--nets`, by whole name token, and only
  under a prefix the board proves is DRAM (#1247). Preview it with
  `classify_ddr_nets` (snippet in the DDR section below). Any DDR net it
  lists as not grouped needs its own `--length-match-group` patterns
- A DDR between two ball arrays (a SoC and its memory) is a bus that the topo
  bus step can route whole where the user asks for that (Step 3, "Buses";
  experimental, off by default).

### Both lines of a fast pair equally long

The finishing command does this too, on the finished board: the two lines of each pair
that is fast by what it is called (`list_nets.py --diff-pairs` prints `fast: PCIe` beside
it) are drawn to within 0.1 mm of each other, from end to end where the pair runs on
through series capacitors. No pair step needs `--diff-pair-intra-match` or
`--ac-couple-match` for it: what a step matches early takes ground from the nets still to
come. USB 2, CAN and an amplifier's inputs are left alone. Two things are yours to do, before
the chain starts:

- `/find-high-speed-nets` reads in the datasheets how equal the lines of each link have to
  be, of buses of single nets (RGMII, ULPI ..) as well, and records it on the board
  (its Step 7); the finishing command goes by that first.
- Where the user gives a budget for a pair, declare it as a `.kicad_dru` rule
  (`(constraint skew (max ..) (within_diff_pairs))`): KiCad grades it too.

Report to user:
- List of detected differential pairs (or "none found")
- Whether `route_diff.py` is needed
- Whether DDR/length-matching is needed

### High-Speed Signal Check (delegate to /find-high-speed-nets)

The board's speed tier - and the `--gnd-via-distance` to use - is the
`/find-high-speed-nets` skill's job: it classifies nets into speed tiers
(datasheet lookup, rise-time estimates) and maps tiers to recommended distances.
Follow that skill's methodology here (its quick net-name/footprint scan decides
whether the deeper datasheet pass is worth it). Step 10 rule 10 says which tiers
get a GND-via step; when the plan has one, put the recommended distance into
it. Remember its physical floor: never set
`--gnd-via-distance` below 3 x (via_size + clearance) -- 2.25 mm at the repo's
own defaults (`routing_defaults.VIA_SIZE` 0.5 + `CLEARANCE` 0.25), and MORE on a
board that routes wider. Compute it for the sizes this plan actually passes; the
number is not a constant. Where the GND-via step passes no `--via-size` or
`--clearance`, those sizes are the Default net class of the board it reads
(route_planes reads it; the repo defaults apply only when the board declares
none) -- a class clearance an earlier step's `--clearance` /
`--clearance-ceiling` lowered when it wrote its project back, though never a
class via -- capped by the step's own `--clearance-ceiling` and pinned up to
the physical fab floor. That is how `route_plan_check` R15 prices it given
`--board` (#1709, #1735).

Report to user when presenting the plan, by Step 10 rule 10 (the tier) and
Step 3 of the example chain (what a return via needs):
- High tier or above, with GND poured on two or more layers: "**GND Return Vias:**
  This board has [tier] signals ([examples]). GND return vias are included in
  Step N with `--gnd-via-distance [X]mm`. Let me know if you'd like to skip this
  step."
- High tier or above, with GND poured on one layer: "**GND Return Vias:** This
  board has [tier] signals ([examples]), and this plan pours GND on one layer, so
  it has no return vias: a return via needs GND on a second layer. Let me know if
  you'd like GND poured on a second layer for them."
- Medium tier or below: "**GND Return Vias:** The high-speed scan found [tier]
  signals at most ([examples], or only low-frequency I2C/UART/GPIO), so this plan
  has no return vias: after the Step 2 route comes the finishing command. Let me know
  if you'd like them anyway."
  Say what the SCAN found, not that the vias are "optional" -- optional invites
  dropping them on a board where the scan simply was not run, and a missing
  return path is not visible in any DRC.

It ALSO records how equally long the lines of each link have to be (its Step 7), on the
board this chain starts from: no command of the plan names it, the finishing command reads it.

And it records which parts are a CARD'S EDGE (its Step 8): the rows of contact fingers by which
an M.2 or SODIMM module, a PCIe card or a cartridge plugs in. **Do this one on every board that
is such a card, even where the scan above needs no datasheet**, before the first command of the
chain: `connect` pads are known to every step, plain ones are not, and a via drilled in a contact
finger makes the card useless. No command names it either: every step, from the fan-outs on, reads the
record and keeps vias and other nets' tracks out of the fingers, and `check_drc.py` reports any
there as `keepout`. (`autoroute.py` run by itself has no one to tell it: it knows the edges that
KiCad's pad type marks and those on record.) Say in the report which parts were recorded.

And it records **the antennas, the radio lines and the crystals** (its Step 4.5; `docs/circuit-record.md`).
**Do this one on every board too, before the first command of the chain.** What is an antenna, and which net
leads to it, you find from the circuit and the datasheets: the radio's pin, what stands in series from there,
what the line ends at; a module with an antenna in its own end; copper drawn in turns. A name is a hint, no
more. No command names the record; every step reads it: a crystal's lines and a radio line are laid before
their chip is fanned out, on one side and without a via, the radio line as wide as its ohms ask; no pour, track
or via goes into an antenna's area; nothing foreign goes between the pads of a crystal, a coil or a filter.
(`autoroute.py` run by itself has no one to tell it. It goes by what the board file calls such parts, pins and
net classes, and says in its log which it took by that alone.) Say in the report what was recorded, and what you
could not settle.

`/find-high-speed-nets` ALSO reports **controlled-impedance nets**: DDR SSTL, a line the designer asks
an impedance for, balanced radio lines (100 ohm) and the other impedance-controlled diff interfaces. Thread
these into the plan (a radio line of one conductor needs nothing here: it is on record):

- **A net whose class names a KiCad 10 tuning profile is sized already** (#1936):
  `list_nets.py --design-rules` prints `[CLASS] follows KiCad's tuning profile
  ...`. Every step draws it at the profile's width on each layer, and couples a
  pair at the profile's gap, whatever `--track-width` and `--diff-pair-gap` the
  step is given. So give it no `--impedance` and no step of its own: it stays in
  the diff-pair step or the general signal route. `check_impedance.py` lists any
  of its copper that came out off the profile.
- **Differential** impedance nets stay in the diff-pair step (Step 2) — just add
  `route_diff.py --impedance <ohms>`.
- **Single-ended** impedance nets (DDR SSTL 40) get a **dedicated
  `route.py --impedance` pass placed AFTER diff pairs and BEFORE the general
  signal route** (Step 2b below). They must then be **excluded from the general
  signal route** (`"*" "!CLK50"` — the plane nets stay IN that route, #562) and
  counted in the Step 5b ledger as
  claimed by the impedance step — otherwise a later rip-up re-routes them at the
  wrong width.
- Impedance width is computed from the **stackup**: if the board has only KiCad's
  default stackup, lead the report with that warning and run `/recommend-stackup`
  first. The width of a radio line on record is made by the same stackup.

If no controlled-impedance nets are found, omit Step 2b.

### Step 2b-i: Coplanar (CPW-over-ground) — decide this WITH the plane step (#486)

An impedance trace on an **outer layer that will also carry a GND pour** is not a
microstrip: the side ground pulls Z0 down hard, so hitting the target needs a
**narrower** trace (e.g. 0.277 mm instead of 0.376 mm for 50 Ω on 0.2 mm FR4).
Routing the microstrip width through a pour lands the trace well below target.

The router cannot detect this — the trace width comes from your declaration,
not from sensing copper. So this is **your decision to make in the plan**, and
it must be coordinated across two steps. (With the pour-first order, an
outer-layer GND pour normally comes from Step 1 (the pour; Step 1c is the decap
pass) — give THAT call the matching
`--zone-clearance G`; a pour-first pour makes the declaration safer, since the
copper the trace is sized against actually exists when it routes.)

**Declare coplanar when ALL of these hold:**
1. The impedance net routes on an **outer layer** (`F.Cu` / `B.Cu`). Inner layers
   are stripline; the flag is ignored there.
2. A `route_planes` step in this plan pours **GND on that same layer** — or the
   board already has an outer-layer GND pour that will survive.
3. You can name the gap: it is the pour's zone clearance.

**If you are not pouring on the signal's own layer, do NOT pass `--coplanar-gap`.**
A coplanar declaration whose pour never arrives leaves the trace too narrow, i.e.
impedance too HIGH — the opposite error, equally wrong.

**Coordination — one number, three places:**

```bash
# choose ONE gap G (the pour's clearance; near the fab floor, e.g. 0.2)
# 1. route the impedance nets, declaring G
python3 py_router/route.py in.kicad_pcb s2b.kicad_pcb --nets "CLK50*" \
    --impedance 50 --coplanar-gap 0.2 --clearance 0.2

# 2. pour GND on the SAME layer with a MATCHING zone clearance
python3 py_router/route_planes.py s2b.kicad_pcb s5.kicad_pcb \
    --nets GND GND --plane-layers F.Cu B.Cu --zone-clearance 0.2

# 3. verify the declaration actually held
python3 py_tools/check_impedance.py s5.kicad_pcb --coplanar-gap 0.2 --nets "CLK50*"
```

- `--coplanar-nets "<patterns>"` narrows the declaration to some nets in a call;
  omit it and every net in that call is treated as coplanar. Since Step 2b is
  already a dedicated impedance pass over exactly those nets, omitting it is
  usually right.
- `route_diff.py` takes `--coplanar-gap` but has **no** `--coplanar-nets` (the
  diff engine bakes one width per layer). Split interfaces into separate calls.
- The gap must be **achievable**: it is a pour clearance, so it cannot be below
  the fab floor, and near via antipads / pads the real gap will be wider. The
  `check_impedance.py` audit (item 3 above) reports how much of each net
  actually achieved it; the length over the net's OWN pads (and the pour's
  clearance step past them) is listed as `at its own pad` and never breaks
  the declaration (#1582). It reads the gap on KiCad's own fill (#1624): the
  fill stored in the board, else the fill model, which its JSON names as
  `gap_source`; it runs no refill, so grade a `fill_for_delivery.py` copy to
  read KiCad's own fill.
- **When G is larger than the chain's routed clearance**, this meets the pour
  step's rule never to pour wider than the routed clearance (Step 1 of the
  example chain). KiCad fills a pour at
  the larger of its zone clearance and each item's net-class clearance, so if
  the coplanar nets are in a net class whose clearance is G, pour at the
  chain's clearance: those nets get G and every other net the chain's
  clearance. With no such class, `--zone-clearance G` is the only way to get
  G -- the one exception to that rule, and it holds every other net's pour
  off by G as well.

**Report to the user** which nets you declared coplanar, the gap, and the plane
step it is tied to — this is a coupled choice they may want to override. If the
board has no outer-layer pour planned, say so explicitly and note that the
impedance nets are being routed as plain microstrip.

### Step 4c: Keep noisy nets away from sensitive ones — ONLY when the signal types demand it (#1146)

`--keep-away AGG:VICTIM:GAP` (`route.py` and `route_diff.py`) makes the router
prefer to keep one group's copper GAP mm (edge to edge, same layer) from the
other group's. It is a SOFT cost above the clearance, which stays the hard floor:
while a net of either group routes, every cell inside the band around the other
group's tracks, vias, pads and pours (a pour's band is drawn from its zone
outline) costs extra. A rule sees the routed layer only; append `:adjacent`
(`AGG:VICTIM:GAP:adjacent`) to also price the other group's copper on the copper
layers next to it, in plan view, when coupling to the next layer matters. Nets of one group still route against
each other at the normal clearance. It exists for crosstalk on mixed-signal
boards. It is NOT a spreading knob (that is `--track-proximity-cost`), and it
costs search time and some wirelength, so **add a rule only when you are sure,
from what the nets carry, that one group would couple noise into the other.**
Most boards get none.

**Add a rule only when ALL of these hold:**

1. **An aggressor group exists, by function:** clocks (MCLK/BCLK/LRCLK, crystal
   or oscillator outputs, SPI/QSPI SCK, DAC/ADC sample clocks), switching nodes
   (buck/boost SW/LX/PH, gate drives), relay / solenoid / motor coil drives, PWM
   outputs, fast single-ended buses.
2. **A victim group exists, by function:** analog audio paths (codec/DAC/ADC
   analog I/O, mic and line inputs, headphone and line outputs), ADC and sensor
   inputs (especially high-impedance ones), voltage references (VREF), op-amp
   inputs, PLL loop filters, regulator feedback (FB) nodes, RF feeds, and the
   crystal pins themselves (XTAL in/out are victims of digital neighbours).
3. **You confirmed each net's role from the parts it connects**: the codec,
   ADC, op-amp, crystal, regulator or relay its pads belong to, and the pin
   function (`pad.pinfunction`, or the datasheet when that is empty). A net
   name alone is not evidence, and a generic `Net-(R12-Pad2)` is no evidence
   at all.
4. **The aggressor is routed or poured copper, the victim routed copper.** A
   victim that lives only on a plane is not a keep-away subject; an aggressor
   pour (a switch node's or a high-current net's) is, on its own layer.

**Do NOT add one when:**
- the board is purely digital;
- the "victim" is a power or ground net (planes, widths and return vias handle those);
- the two groups sit in separate regions with no shared corridor;
- the only motive is to spread routes;
- you cannot name both signal types with confidence. Say so in the plan and ask
  the user rather than guess.

The two halves of a differential pair belong on the SAME side of a rule, never
on opposite sides.

**Writing it.** Each side is comma-separated net patterns, resolved exactly as
`--nets` resolves them (`*`/`?`, `!` excludes), and/or net classes as
`class=NAME`. Use classes when the board's project already sorts the nets that
way: `class=Digital:class=Audio:0.5` is KiCad's
`A.NetClass == 'Digital' && B.NetClass == 'Audio'` as a soft rule. The class
list is printed by `list_nets.py --design-rules` (Step 4). `!class=NAME`
removes a class, and `class=Default` means every net no class claims. Write one
rule per gap, and repeat the flag. Rules are split on spaces, so a space inside
a net or class name is written `?` (`class=High?Speed`).

**Never use a catch-all side.** `class=Default`, `!class=Audio` or a bare `*`
on the aggressor side pulls in GND and the power nets, so every ground via, pad
and pour-tap track grows a band and the victims have nowhere to go. Name the
aggressor signals (or their own class) instead.

**Choosing the gap** (edge to edge), from the coupling being guarded against:
- **0.3 mm:** slow or static digital (LED, GPIO enables) near analog.
- **0.5 mm:** ordinary digital (I²C, SPI data, UART) near audio or ADC inputs.
- **1.0 mm:** clocks, switching nodes and coil drives near sensitive analog.

These are the values the issue's own audio board used. A wider band eats
corridor capacity on every layer the groups share, so do not go wider without
a reason.

**What it buys, measured** (2026-10-05, four in-repo boards, each run graded
against its own no-rule route by the same report):
- **Dense, interleaved groups** (a 4-layer MCU board, its PWM/QSPI/clock/debug
  lines against its ADC inputs, 0.1 mm clearance): in-band length fell 68-79% at
  every gap from 0.3 to 2.0 mm (at 1 mm: 539 → 135 mm). Completion, vias,
  wirelength and DRC stayed flat, at 3-15% more wall time.
- **Crowded corridors** (a 4-layer USB debug-adapter board): 32-41% less
  in-band length, for 3-5% more wirelength. Costs 1 and 2 left exactly the
  same 40 mm, so that residue is forced: it is the capacity answer.
- **Groups already apart** (two boards whose groups sit in separate regions):
  identical routes. A rule costs nothing where there is nothing to avoid.
- **Cost:** 0.25 was clearly weaker (203 vs 135 mm on the dense board at
  1 mm), and 1-2 bought little more than the 0.5 default.

**A net a rule prices is not in the run's joint plan** (Step 2): it is searched after
the planned nets, round their copper. One more reason to name the nets that matter
and no more.

**Keep both knobs at their defaults:**
- `--keep-away-free` (default 1.5) is the radius around a net's OWN pads where
  the band is not priced. It lets a relay coil pin leave the relay beside its
  contact pins, and a codec clock pin leave the codec beside its analog pins.
  At 0 those pins pay the band from their first step, and the detour shows up
  as in-band length on nets that had no other way out.
- `--keep-away-cost` (default 0.5) is the cost per cell inside a band, in the
  same unit as the other proximity costs.

Put the SAME rules on every routing step that routes either group: the signal
route (Step 2), and the diff-pair step (Step 2a) and the impedance step (Step 2b)
when one of their nets is in a group:

```bash
python3 py_router/route.py board.kicad_pcb --nets "*" \
    --keep-away 'MCLK,BCLK,LRCLK:/AIN_*,/AOUT_*:1' \
    --keep-away '/LED_*:/AIN_*,/AOUT_*:0.3' \
    --output board_routed.kicad_pcb
python3 py_router/route_diff.py board_routed.kicad_pcb --nets "/USB_D*" \
    --keep-away 'class=Digital:class=Audio:0.5' \
    --output board_routed2.kicad_pcb
```

In a GUI plan the rules ride the step's `keep_away` param, which is the Advanced
tab's one-line Keep-away field: rules separated by spaces, used by both the Route
and the Differential tabs.

**Declare it once, in the design brief, when the board has one** (#1253). Put
each rule in the brief's `keep_away` list (`<board>.design-brief.json`, one rule
per entry, as a string or `{"rule": ..., "why": ...}`). `route.py`,
`route_diff.py` and the GUI read that list off the brief beside the board and
add it to any `--keep-away` they are given, so no step has to repeat it. The
run prints `Keep-away: N rule(s) read from the design brief`. Every routed
output carries the brief, so later steps keep the rules. A malformed rule in
the brief stops the step with the rule parser's message (exit 2). The same
list is graded on the PLACEMENT by `check_floorplan`, before any track exists.

**Grade it, and report it.** A run with rules prints a `Keep-away (...)` line and
writes `keep_away` into JSON_SUMMARY: `in_band_mm` and `nets_in_band`, plus
per-net `in_band_mm`, `min_spacing_mm` and `closest_net`, with `not_measured`
(what the rules did not look at: other layers for a rule without `:adjacent`)
and, when a rule's net pours, `pour_measured_on`. The cost is soft, so
in-band length that remains means the router found no other way through. That is
a capacity answer (a corridor too narrow for the gap, or placement putting the
groups side by side), and you must report it rather than hide it. Tell the two
apart by grading the placement against the same rule: with the rule in the
brief, `check_floorplan.py <board> --intent <intent>` (the intent emitted from
that brief) prints a `keep_away` WARN for each part pair whose pads already sit
inside the band, with both pads' sides, and a `keep-away <rule>: closest ...`
line when none do. A pad pair inside the band is the placement; none is the
corridor. Then suggest a placement change (naming the part pair the grade
named), a user-drawn guide corridor, or a `User.2` keepout around the analog
block if it matters. The placement grade is plan view: a pair on opposite faces
is reported with its sides, and you judge it. `--keep-away-cost 0` measures a board against the
rules without changing a single route.

**Keep the better run.** Route the step once more with the same rules at
`--keep-away-cost 0` and compare the two the way every retry is compared:
`check_connected` and `check_drc` at the routed clearance first, then in-band
length. Keep the rule only when completion and DRC are no worse and in-band
length fell; a rule that buys separation with a new open net or a new DRC
violation is not kept.

**Other soft costs can quietly weaken it.** The band shares the per-layer cost
map with track proximity, ripped-route ghosts, plane fragility and history,
and in the default max composition a cell pays the LARGEST of them, not their
sum (`KICAD_PROXIMITY_SUM` adds them instead). So a retry at
`--track-proximity-cost 2` prices the cells beside a routed track at up to 4x
the 0.5 band, and near those tracks the rule stops telling the two groups
apart. After any soft-cost retry, re-read `keep_away` in JSON_SUMMARY and reject a
result whose in-band length grew.

**Presenting:**
- When added: "**Keep-away:** `MCLK,BCLK:/AIN_*:1` — U4's I2S clocks share the
  corridor with U7's analog inputs (codec analog pins, datasheet section N)."
- When not added: "**Keep-away:** none — no clock/switching-node and analog mix
  found (all-digital board)."

### Step 4d: A clearance rule that keeps two groups apart — one route step per group

**When it applies:** the board's `.kicad_dru` has a clearance rule between two
groups of nets (`autoroute.py` does the same by itself), for example `(constraint clearance (min 1mm))` for fast lines
against comparator inputs. Unlike `--keep-away` (Step 4c), this is a hard
clearance the board itself declares. The check is always one command:

```bash
python3 py_router/list_nets.py <board> --route-groups
```

It prints `Route groups: none` on almost every board, and then the plan is
unchanged. Otherwise it lists two or more groups, each with the `--nets` its
step passes. Before them it may list the switch nodes of converters: a step holds
the short way of such a net before any other route, but only of the nets it routes
itself, so they get a small step of their own, the first.

**Why:** a route.py call prices each obstacle ONCE, at the widest clearance any
net it routes needs against it. In one `--nets '*'` call:
- every fast pad is priced at the rule's 1 mm, because the comparator inputs are
  routed too, and that 1 mm also walls in the fast nets beside it, which need
  only the class clearance from each other;
- every comparator input is priced the same against everything.

Parts whose fast pins alternate on a fine pitch (shift registers, comparator
outputs next to inputs) then have every pin boxed in. Most of the step fails,
and the step spends its time on searches that cannot succeed. Measured on a
detector readout: one all-nets step left 168 of the 265 nets it routed open;
one step per group, the 87 comparator-input nets all closed in 2 minutes and
the 114 fast nets left 10 short in 4.

**What the plan does:** the chain's route step becomes one route.py step per
group, in the printed order, each with the plan's other route flags unchanged:
- first each group the rule binds, by its nets' own names, fewest nets first;
- then every other net, as `'*'` less the bound nets, in the printed `--nets`.

The bound groups go first because they are the constrained nets: a rule that
keeps comparator inputs away from fast lines usually comes with others that
keep the inputs off layers, and copper laid before them takes their only
corridors. The net-coverage rule (Step 5b, R14) accepts the earlier claim,
because nothing pours these nets.

Each step's routed set is then one group, so the rule prices exactly the pairs
it binds: a later step meets the earlier groups' copper as foreign copper at
the rule's value. route.py keeps it that way. A net an earlier step routed in
another group is not one of its rip candidates, because a rip candidate is
priced as a routed net and would bring the mixed pricing back; the run prints
`N pre-existing net(s) left out of rip candidacy`. The same split goes into a
placement run's judging chain (plan-pcb-placement §3.7 writes this skill's
recipe), and `autoroute.py` routes each of its passes this way.
`route_plan_check.py --board <board>` refuses a plan whose route step mixes the
groups (R19), and route.py prints a WARNING when a step does.

**Every route step but the chain's last passes `--defer-audits`.** A route
step ends with passes that only report: the final re-grade of the written
board, the pour-cut audit, the pad-contact and keep-out audits. On a large
board they are a fixed cost per step, and each would read a board the next
group's step is about to change. With `--defer-audits` a step skips them and
records what it owes in its output's `.kicad_pro`; the next route.py step
WITHOUT the flag runs them once, over the whole board, the deferring steps'
nets included. Everything that changes copper still runs in every step, and so
does the improvement gate, but for one thing: the flag says "a later step does
what is done once, at the end", and the last look at the tracks (no stairs, each
end in the middle of its pad or via) is such a thing. `autoroute.py` says the same
to its own route steps by a mark in their environment, since the look is a step
of its own there; you never set that mark.
- A deferring step says so: `DEFERRED (--defer-audits)` on the console,
  `deferred_audits` in JSON_SUMMARY_MIN and `--json-out`. Its tally is its
  passes' own, not a re-grade, so read the chain's verdict off the LAST route
  step (`regrade.deferred` lists the earlier steps' nets it found broken) and
  off the checkers.
- The chain's LAST route.py step never passes it, retries included: a retry
  step added after the planned last one is the new last step.
  `route_plan_check.py` refuses a plan whose last route step defers (R20).
- It applies to any chain with more than one route.py step, not only to route
  groups.

**Presenting:** "**Route groups:** 3: the rule 'fast lines keep 1 mm from the
comparator inputs' binds 87 + 114 nets, routed in steps of their own before the
other 550."

## Step 5: Review Power and Ground Net Strategy (delegate to /recommend-plane-mappings)

Which nets deserve planes and on which copper layers is the
`/recommend-plane-mappings` skill's job: it weighs pad counts and datasheet
current estimates, and assigns layers with SI rationale (GND adjacent to signal
layers for return paths, power planes paired against GND, split layers for
multiple rails). Follow its methodology here, seeded by the `list_nets.py --power`
output, and put the resulting net -> layer assignments into the plan's
`route_planes` steps. Nets it leaves to wide traces become `--power-nets` /
`--power-nets-widths` on the route step instead.

Report to user:
- Identified GND nets and pad counts
- Identified power nets and pad counts
- Recommended strategy (plane vs wide traces) with layer assignments

### Step 5a-tuned: Plane-map derivation rules (measured-optimal; refine the delegate's output with these)

**THE DENSITY GATE COMES FIRST — plane-map aggression must scale with the
board (15-board wave + controlled A/B, 2026-08-17).** The aggressive map
below (outer floods, and rails co-poured on them) is what wins on dense
BGA boards (orangecrab 18 KiCad-unconnected, the best from-scratch result of
five arms; daisho 8-layer: 1 open, 0 new DRC). The SAME map applied to
small boards was the wave's dominant failure source AND its dominant time
sink: outer floods got carved into pad-anchored islands and hairline
(<60 µm) gaps, and every route pass re-oracled the big outer fills.
Controlled A/B on the four regressed boards, changing ONLY the plane map
(floods+fragility=0 → inner-only) with every other step identical:

| board | aggressive map | inner-only map |
|---|---|---|
| a 4-layer board | 7 open, 60s | **0 open, 41s** |
| upduino | 5 open + 2 DRC, 286s | **0 open, 1 DRC, 61s** |
| eis | 3 open, 504s | **0 open, 2 DRC, 115s** |
| a small 2-layer board | 1 open, 428s | **0 open, 0 DRC, 88s** |

And the reverse control on the dense board cuts the other way just as
hard — the same skill chain with the conservative (recorded-style) map
on orangecrab: **26 open at 7687 s vs 18 open at 2028 s** with the
aggressive map (plus ~2000 self-crossing weld-debris warnings on the
conservative arm). The aggressive map on a dense board is BOTH more
complete and ~4× faster; the conservative map on a small board is both
more complete and 3–5× faster. Neither map is "the safe one" — the GATE
is the safety.

**Compute the tier, don't vibe it. This is the ONE definition of DENSE in
this file; everywhere else cites it rather than restating the criteria.
DENSE** = the board has **6+ copper
layers AND** (a populated fine-pitch grid array of ≥100 balls at ≤0.8 mm
pitch, **or** >150 nets). Everything else is STANDARD. Layer count is the
load-bearing half of the gate: on ≤4 layers the outer layers ARE the
routing surface, so floods there lose even next to a big BGA (measured:
eis, 4-layer with a fully-populated BGA-121 @0.8 mm, went 3 opens/504 s
with the aggressive map → 0 opens/115 s inner-only; orangecrab and daisho,
6/8-layer, are where the aggressive map wins).

**STANDARD boards (the measured-optimal default — most boards):**

- **Inner-only pours**: GND solid on the first inner layer (price 6.0);
  the dominant rail (most pads) on the second inner (price 2.5), solid or
  split with other rails — **up to six rails share a split layer**. On 6 and 8
  layers put them where every signal layer has a plane beside it, as the autorouter
  does (its `planes` in `autoroute.py --dry-run`): GND on In1 and the rail on In4;
  GND on In1, the rail on In3, GND again on In6.
  **NO outer-layer floods** — on a small board the outer
  layers ARE the routing surface, and a flood there becomes island debt,
  sub-60 µm gap debt, and board-edge DRC (all three measured). The ground on the
  outer layers comes from the finishing command, when nothing routes any more.
- **Rails past six ride `--power-nets` as wide traces.** Six measured:
  six rails sharing one 4-layer BGA board's In2 poured as one fill island
  per rail (plus a single 0.6 mm² sliver holding no ball), every one of
  the BGA's 97 supply balls on its own rail's main island.
- 2-layer boards: GND flood(s) per Step 8's 2-layer flow (pour LAST on
  dense 2-layer); rails as traces.
- No per-zone fragility overrides — the default fragility field protects
  inner pours correctly.

**DENSE boards (the aggressive map — every rule keys on a MEASURED board
property; derive, don't copy). An agent's choice only: the autorouter pours inner
layers alone before it routes, on every board:**

1. **Outer-layer GND floods (pour-direct service).** Count GND SMD pads
   per outer layer. An outer layer with a substantial GND SMD population
   (≳20 pads, or a fine-pitch BGA's GND balls on it) gets a GND flood:
   pads and balls are then served by FILL CONTACT with zero vias
   (measured: 124 balls pour-served, the first 100% fanout escapes).
   Floods must be carve-free — per-zone fragility `GND@<layer>=0` — or
   later routing fragments them into weld debt. It is an env prefix on the
   route steps, `KICAD_PLANE_FRAGILITY_LAYERS='GND@F.Cu=0,GND@B.Cu=0'`
   (scale 0: signals may cross that pour at no fragility cost and the fill
   reflows around them; unlisted pours keep full price), so it rides the `.sh`
   plan, not the GUI JSON. (This knob is DENSE-only:
   it is exactly what turned small-board floods into island debt.)
2. **One solid inner GND plane, adjacent to the highway.** The unsplit
   reference layer. Price it 6.0 in `--layer-costs`.
3. **Bus-highway layer: derive it, keep it EMPTY and FREE.** Find the
   board's widest bus (largest same-endpoint-footprint-pair net group, or
   the dominant netclass family — DDR data/address, ≥8 nets). The highway
   is the inner layer adjacent to the GND reference spanning the bus's
   endpoints. NO pours on it, cost 1.0 — pricing or pouring the highway
   cost completions every time it was measured.
4. **A rail whose pads live overwhelmingly on one outer layer shares
   that layer's flood.** ≥~80% of the rail's pads SMD on outer layer L
   (termination arrays, e.g. VTT on B.Cu) → co-pour on L (the shared
   layer's split); the pads connect by fill contact and the rail needs
   no inner-layer real estate at all.
5. **Remaining rails: split across the remaining inner layers, grouped
   by pad geography — up to six rails per layer.** Cluster rails
   geographically (5 mm clusters of each rail's pads, as the split groups
   them) and assign clusters per
   layer so each partition stays compact (#662 shape targets: sheet
   compactness ≥0.6, islands ≥0.5). Price rail layers 2.5. Rails past
   six on a layer (or whose region would be a sliver) ride
   `--power-nets` as wide traces instead — a fragmented pour is worse
   than no pour.
6. **Carry the SAME `--layer-costs` vector into `route_diff`** — the
   diff step is otherwise plane-blind and its pairs squat the priced
   layers.

### Step 5a-tuned-ii: Escape completeness sweep (all interior-pad parts)

COMPLETE FANOUT IS THE INVARIANT — never trade an escaped ball for a
routing score. Beyond the big BGAs, enumerate EVERY component with
interior pads the surface router cannot reach (WLCSP/CSP at ≤0.5mm pitch,
staggered no-lead arrays — the issue-#144 class) and give each its own
fanout step (`underpad` + via-in-pad at the pitch-derived fab-floor via)
BEFORE the route step. On the benchmark, three 0.4mm WLCSP regulators
nobody had ever fanned were part of the winning plan. A board-wide sweep:
for every footprint, compute min pad pitch and whether any pad is
enclosed by other pads on all four sides; plan an escape for every hit.

### Step 5a-tuned-iii: Length matching from the board's own classes

If netclass names carry length-match hints (`*_LM<tol>`, `*length*`,
DDR-class groupings), wire them into the route step:
`--length-match-group auto --length-match-tolerance <tol>` and
`--time-matching` when the bus spans layers — but `--time-matching` ONLY
on a board with a real stackup (it converts length to delay through the
dielectrics; on KiCad's default stackup it computes garbage — the Step 10
rule-1 no-stackup precedence applies to it exactly as to `--impedance`).
The board's classes are the author's spec — honor them even when the
recorded chains never did.

## Step 5b: Net-Coverage Reconciliation (mandatory — do not skip)

The stages partition every routable net by glob pattern, and the patterns are
**not** reconciled automatically. The failure mode this step prevents: a net is
*excluded* from one stage (`!X`) but never *claimed* by a later one, so it
silently gets zero copper and the run "completes" with it fully unrouted. This
is exactly how `GNDA` (an analog ground tied to `GND` through a single 0Ω/
ferrite) was dropped — excluded from the signal route as a "power net", yet never
added to the plane step's `--nets`, ending with 0/23 pads connected while the run
reported success.

**The invariant: every routable net (≥2 pads, not no-connect) must be claimed by
a stage. A net a route step excludes (`!X`) MUST be claimed by another: Step
2b's impedance pass, or a LATER route step whose `--nets` takes it.** A claim
before the exclusion does not count: the last route step to see a net is the
one whose in-run finalize answers for it.

Before running any command, write the net-handling ledger and reconcile it
mechanically — do not eyeball it:

1. **Assign every routable net to one handler:**
   - `route step` — ordinary signals AND the plane nets (#562: the route step
     takes `"*"`; plane pads weld into their pour via pour-launch and the
     in-run finalize taps whatever fill can't reach)
   - `diff-pair route` — detected pairs
   - `impedance SE route (Step 2b)` — single-ended controlled-impedance nets (DDR SSTL
     40 ohm, a line of 50 ohm the designer asks for); the only nets the route step excludes for good
   - `pour` — nets the plane step pours; they are ALSO in the route step (see above).
     In Step 8's pour-last flow the signal step, which runs before that pour
     exists, may leave the poured net out (`--nets "*" "!GND"`), and the
     closing route step after the pour claims it
   - `wide trace` — power carried via `--power-nets` widths (never excluded)

2. **Diff the pattern lists (#562 rules).** Three checks, and note that the old
   "every poured net must be excluded" rule is now exactly backwards — a
   poured net that no route step after its pour claims is the bug, because
   nothing then welds its pads to the pour:
   - every net a route step excludes is a Step-2b impedance net or is claimed
     by a LATER route step;
   - every Step-2b impedance net is excluded from a route step;
   - every poured net MUST appear in the route step's `--power-nets` (that is
     where the finalize's taps and welds get their width).
   ```python
   from fnmatch import fnmatchcase
   route_steps  = [["*", "!CLK50"]]         # each route.py step's --nets, in plan order
   plane_nets   = {"GND", "+3V3"}             # the nets route_planes.py pours: a split
                                              # layer's "+3V3|+5V" is +3V3 and +5V
   impedance_se = {"CLK50"}                 # nets routed in Step 2b (route.py --impedance)
   power_nets   = {"GND", "+3V3"}             # the --power-nets on the route steps
   def claims(step, net):                     # the router's order: includes add, "!" removes
       return (not any(p[0] == "!" and fnmatchcase(net, p[1:]) for p in step)
               and any(p[0] != "!" and fnmatchcase(net, p) for p in step))
   excluded = [{p[1:] for p in step if p[0] == "!"} for step in route_steps]
   orphans = {n for i, ex in enumerate(excluded) for n in ex - impedance_se
              if not any(claims(later, n) for later in route_steps[i + 1:])}
   assert not orphans, f"Net-coverage gap: {sorted(orphans)} handled by no stage"
   unexcluded = impedance_se - set().union(*excluded)
   assert not unexcluded, f"Step 2b nets no route step excludes: {sorted(unexcluded)}"
   unsized = plane_nets - power_nets
   assert not unsized, f"Poured but no route-step width: {sorted(unsized)}"
   ```
   Do not proceed until all three are empty. `route_plan_check.py` R14 runs
   the same checks on the emitted plan (Step 9).

3. **Secondary grounds / split rails** (`AGND`, `GNDA`, `DGND`, `VREF`, or any rail
   tied to its parent through a single 0Ω resistor or ferrite bead — find the tie
   with `list_nets.py`: the part with one pad on each net). These are real,
   separate nets. Pour each ground of many pads as **its own local region** on every
   layer the main ground has (`--nets GND GNDA --plane-layers B.Cu B.Cu`: the plane step
   divides the layer between the two, each has the ground nearer to its own pads) and let
   the single tie component join it to the parent. Many is what designers pour a supply from
   (`poured_supplies.py`): 17 pads on two and four layers, 10 on six, 6 on eight.
   `autoroute.py` does the same, and the last pour of the finishing command gives it the
   same part on the other layers. A ground of fewer pads is laid as tracks, as designers
   mostly do, unless the datasheet of its part asks for a field of its own. **Never** merge it into the parent plane (that shorts the split and
   defeats its purpose — a green connectivity check then hides an electrical error)
   and **never** leave it out (that leaves it unrouted). Give each its own `--nets`
   entry in the plane step, so it appears in BOTH lists in step 2 above.

### Step 5c: Record the isolation (every board, before the first step)

A ground poured over the whole outline goes under an isolator and up to the other
side's pins, and the distance that part was bought for is gone. So every step that
pours keeps each pour on its own side of the board's barriers, pours each side's
ground over its own parts, and pours nothing over a side that has no ground. It has
to know the barriers for that, and you tell it: look for them on every board.

1. **Which parts isolate.** Go through the parts with two rows or two groups of
   pins: optocouplers and digital isolators, isolated transceivers, converters and
   gate drivers, transformers (Ethernet, a supply's, a battery monitor's), relays and
   reed contacts, a mains entry. Read the datasheet for each one; a name, a reference
   or a footprint is a reason to look, not an answer. A relay whose contacts switch a
   line of the same circuit isolates nothing, nor does an optocoupler with one ground
   on both sides. A choke, a ferrite and a 0 ohm link conduct.
2. **What stands on each side**: which ground it is poured with, or that it has none
   (mains, a relay's contacts, the cable side of a transformer).
3. **How far apart**: the creepage the datasheet or the board's voltage asks for. Leave
   `mm` out where you do not know it: the distance between the part's own two rows of
   pins holds then.

Record both kinds on the board the chain starts from
([What the Parts Are, on Record](../../../docs/circuit-record.md)):

```bash
python3 -X utf8 - <<'PY'
import sys; sys.path.insert(0, 'py_router')
from circuit_record import save_circuit
save_circuit('board.kicad_pcb', {
    'barrier': [{'part': 'U9', 'sides': [['1', '2', '3', '4'], ['5', '6', '7', '8']], 'mm': 8,
                 'why': 'isolated CAN transceiver, 5 kV, creepage 8 mm (datasheet, page 6)'}],
    'domain': [{'ground': 'GND2', 'parts': ['U9', 'J4'], 'why': 'the bus side: U9 pins 5 to 8 and the connector'}],
}, by='plan-pcb-routing')
PY
```

A board without a barrier is recorded so too (`{'barrier': {'none': 'one supply, one
ground, no part between'}}`): no step looks for one then. Where nothing is recorded, as
when `autoroute.py` runs by itself, the steps read the barriers off the circuit
([route-plane.md](../../../docs/route-plane.md#a-pour-stays-on-its-side-of-a-barrier)).

Then read what the plane step and the last pour print, one line for each side: `GND kept
off the area of GND2, 15 part(s): 8 mm, the distance of the pads of U9`. A side you
recorded that is not named there, or one named that you did not record, is a mistake to
find before you go on. The routing steps keep each side's tracks and vias at that distance too,
as far as the way round is worth it: a net with no better way is led nearer. No check of the
board reports it; the last pour's line does, `LOOK: a track or via comes to 0.99 mm, on F.Cu at
(36.64, 107.64)`. On a barrier that isolates mains or a person, go to each such place and mend it
(a part moved, a net routed again by hand), or tell the user.

## Step 6 (analysis): Generate Routing Plan

Based on the analysis, generate a step-by-step plan. The general order is:

### Routing Order Rationale

1. **Pour the planes FIRST** — before fanout, before any routing. A bare
   `route_planes`
   call: nets + layers only. NO `--add-gnd-vias`, NO `--stitch-vias` — those
   adapt to signals that don't exist yet (the old #56 hazard) and belong in
   Step 3. (The pour cannot rip at all any more: `--rip-blocker-nets` and the
   other tap knobs were REMOVED from `route_planes` with the tap machinery.) Why the pour comes first (#424, measured):
   the fanout's plane-drop vias connect to a still-intact pour immediately, and
   the **plane-fragility field** (default on: `KICAD_PLANE_FRAGILITY_COST`,
   2.0 mm-equiv, `=0` reverts) then makes every later routing step pay to cut
   the real fill where it is narrow — so signals cross planes mid-pour, not at
   necks. Measured on a 4-layer corpus board, this order + the field: power nets fully connected,
   +3V3 pour ONE intact island, GND weld copper cut to a third, connectivity
   net-better, DRC clean. With planes poured signals-first style instead, the
   pour under a BGA arrives pre-shredded and every drop via needs repair welds.
1a. **Buses — the topo bus step (EXPERIMENTAL), only where the user has asked
   for it** (Step 3, "Buses"); in every other plan there is no such step.
   `awx/route_bus.py`, on the
   poured board, before any other fanout, on the buses Step 3's `--find` lists
   (a ball array to another ball array
   -- a DDR, two memories on the same lines, an LVDS bus -- or to a fine-pitch
   row part: a QFN PHY, an FFC). It
   plans and lays each whole -- its fanout at both ends, the order and layers
   of every lane, the vias -- handing it on protected. It is still experimental
   (the `awx` research tree): check what it hands on (Step 1a). The other
   arrays' fanouts follow it, round its protected nets.
1b. **Fanout** (if needed) - Escape routing on the poured board. Exclude the
   plane nets (`"*" "!GND" "!VCC"`) — that exclusion marks them for automatic
   **plane-drop vias** (#424), and because the pour already exists the drop
   pass can skip a via entirely where the fill already covers the ball
   (pour-direct) and land the rest on intact copper.
1c. **On a board with a BGA/PGA, after ALL fanouts are done — once, not
   per-BGA — run `place_fanout_clearance.py`** to clear decoupling-cap /
   fanout-via collisions (#130) before routing. The pass is board-global (it
   reads every via and every BGA), so one late run sees everything; running it per-BGA
   compounds cap displacement and changes what later fanouts route around.
   It moves only parts near a BGA's ball field, so a board with no BGA, whose
   only fanouts are `qfn_fanout.py`, skips it (#1710).
   A cap it leaves in DRC with a BGA's fanout copper: re-fan that BGA with
   `--immovable-refs <REF>` and run the pass again (#1521). See Step 1c.
2. **Differential Pairs** - The most constrained routes claim their channels before
   anything else can block them (if present). Add `--impedance <ohms>` for the
   controlled ones (USB/Ethernet/LVDS/balanced-RF; from `/find-high-speed-nets`).
   May peel far-apart "terminal" pads (e.g. spread-out test points) off the coupled
   chain and leave them for the signal-routing step (reported as
   `single_ended_followup_nets`, issue #121). (The pour is not an obstacle to
   them — pours never block the router; the fragility field only prices
   plane-severing paths.)
2b. **Impedance-controlled single-ended nets** (only if `/find-high-speed-nets`
   found any - DDR SSTL = 40 ohm, a line the designer asks an impedance for; no
   radio line, which is on record - whose net class
   names no tuning profile: one that does is sized by it in every step). A dedicated
   `route.py --impedance <ohms>` pass, routed here - after diff pairs, before the
   bulk signal route - because they need a stackup-derived width and a short,
   direct path over a clean ground reference, so (like diff pairs) they must claim
   their channel before the bulk signals fill the area. Requires a real stackup
   (see Step 2 stackup check). These nets are then EXCLUDED from step 3.
3. **Route ALL nets (#562)** - `--nets "*"`, plane nets INCLUDED: their pads
   weld into the pours via pour-launch anchors (default on) instead of routing
   as track webs, and the run FINISHES with the in-run plane finalize (taps +
   region joins + cleanup + KiCad-oracle verify, stubborn links joining the
   final reconciliation). Pass the plane nets in `--power-nets` with widths.
   Exclude only the single-ended impedance nets from step 2b (`"!CLK50"`) -
   re-routing those would drop their controlled width. This step also finishes
   any diff-pair pads peeled off in step 2, so keep the diff-pair nets in its
   selection (the `"*"` covers them). The fragility field steers it away from
   severing the Step 1 pours.
4. **Finalize planes (only at the tier Step 10 rule 10 names)** -
   Re-run `route_planes` with the same nets/layers plus `--add-gnd-vias`: an existing
   same-net zone is REPLACED in place, and the return vias now adapt around the finished
   signals — the #56 ordering concern lives here, not at the pour. This step cannot rip
   either -- the pour never taps, so there is no blocker to clear.
   **No stitching grid (`--stitch-vias`) here, on any tier.** The layers of the ground are
   tied by the finishing command (step 5, `ground_finish.py`), on every board and with every
   track laid: a via where a field of ground would be dropped by the fill, where a signal's
   return current has a long way round, where a stretch of ground hangs loose.
   A board gets one of the two, and the ties do what a grid is laid for: on 67 finished
   boards drawn at random 1,894 ties kept 51,330 mm² of
   ground that the fill drops, on 47 boards, and gave 45 % of the layer changes a way back of 10 mm or less (28 %
   without any); 2,021 vias of a grid at a twentieth of the wave of 1 GHz kept 3,352 mm² and gave
   30 %.
   What the speed tier adds is the DISTANCE: at high tier or above `/find-high-speed-nets`
   records the frequency of the board's fast lines (`fast_line`, `mhz`), and the ties leave
   no ground farther from one than a twentieth of the wave of the highest; without a record
   20 mm. Do not hand-pick a pitch from corpus statistics.
   `--stitch-vias` (with `--stitch-max-freq`, the same formula) is for a board that you
   finish without the finishing command and for a supply poured on two layers;
   `--stitch-edge-fence`, a row of vias along the board's edge, where the user asks for one
   against radiation.
   **Do not recommend `--add-teardrops`** (7% of human boards use teardrops)
   and **do not set `--thermal-relief`** — leave the tool's default connection
   style alone: the finishing command (step 5, `ground_finish.py`) gives the ground's
   soldered pins their spokes once all copper is laid. The one exception is re-pouring a designer's thermal-relief
   pour that should keep its relief (Step 3, "A pour the board already
   has"); `route_plan_check` R07 allows the flag only then, with `--board`.
5. **Finish the board** - `autoroute.py <the last routed board> <the finished one>
   --finish --given <the board the chain started from>`, once, after every route step,
   retry and hand join: the last passes while a net is open, areas for the supplies
   that lie in tracks, the stairs taken out of the tracks, patches at the converters,
   the power tracks as wide as they fit, ground on every layer, tied, as far off the other nets as
   leaves it whole and its soldered pins by spokes ("Finish the board: the chain's last command").
6. **Verification** - DRC and connectivity checks, on the finished board (plane repair
   is inside step 3's finalize — there is no separate repair step, #562)

### Example Plan Output Format

Present the plan to the user as a numbered list with explanations:

```
## Routing Plan for board.kicad_pcb

### Board Summary
- 2-layer board (F.Cu, B.Cu)
- 174 nets, 25 components
- Unrouted (0 existing traces)

### Components Requiring Special Handling
- **U9 (PGA120)**: 120-pin grid array - use bga_fanout.py for signals only

### Differential Pairs
- None detected

### Power/Ground Nets
- **GND**: 42 pads - use plane on B.Cu
- **VCC**: 23 pads - use plane on F.Cu (or wide traces if planes not desired)

---

## Step-by-Step Routing Commands

### Step 0 of the example chain: Keep copper out from under the screw heads (mounting holes, #1442)
A mounting hole is checked against the board's hole clearance only: the screw
head, washer or standoff that sits on it is not in the board file, so a route
can run right up to the hole and pass every DRC. Before the first step, write
each bare mounting hole's screw-head ring as a copper keep-out (tracks and vias
forbidden, the pour allowed):

python3 -X utf8 py_router/add_rule_area.py board.kicad_pcb board_step0.kicad_pcb \
    --name MOUNT --mounting-holes 2>&1 | tee /tmp/step0_mount.txt

When placement left a floorplan intent whose `covers[]` rows declare `holes[]`
(where a module over a connector is screwed down), add `--intent <intent.json>`:
each such site gets the same ring, named `MOUNT_<connector>_H<n>`, where
check_assembly's `mountable` grades it (#1636). Nothing else keeps copper off a
cover's hole site, and one track through it turns the cover from mountable to
not after the route. A site where the board's own hole is fitted is left to
that hole.

A mounting hole here is a footprint that is one round drill of 2 mm or more
with no signal net, or a closed Edge.Cuts circle of 2 to 7 mm that is not the
board's outline (written as `<name>_CUT1`, `<name>_CUT2` ...). A wider
Edge.Cuts circle is a window (a lens, a tube, a cable cut-out), not a screw
hole, and gets no ring: 7 mm is ISO 273's coarse clearance hole for M6. A hole
whose pad carries a net (a ground ring) gets no area, since its own copper has
to reach it. The ring reaches 0.4 x the drill past the hole's edge (an ISO 7380
head); pass `--ring MM` for a wider washer or standoff.
(The autorouter has no such step: before `autoroute.py`, run this command yourself.)
Read the list it prints, one line per ring with its drill and its width: a hole
that takes no screw (a test-fixture or alignment hole) needs no ring. Leave it
out by the name the run prints: `--skip CUT2 H5`. When it writes nothing ("no
mounting hole to write a ring for"), go on from `board.kicad_pcb`; otherwise
every later step reads `board_step0.kicad_pcb` in its place, and check_drc
grades the areas like any keep-out (`keepout`). Measured over the corpus's
mounting-hole boards, the rings cost the routed result nothing.

### Step 1: Pour the Power Planes (FIRST — before fanout and routing, #424/#562)
A bare pour: nets and layers ONLY. No `--add-gnd-vias`, no `--stitch-*` —
those adapt to signals that don't exist yet and run in Step 3 instead. **The pour runs FIRST, before fanout**: the fanout's
plane-drop pass then sees real fill, so a ball the pour already covers needs
no via at all (pour-direct) and the ones that do get a via land on intact
copper. The pour step itself does no routing at all (#562: it places no taps
— the route step's pour-launch and in-run finalize own every plane pad).
The default-on plane-fragility field
(`KICAD_PLANE_FRAGILITY_COST`, 2.0 mm-equiv; `=0` reverts) then charges every
later routing step for cutting the fill where it is narrow — signals cross the
planes mid-pour instead of severing them at necks.

python3 -X utf8 py_router/route_planes.py board.kicad_pcb board_step1.kicad_pcb \
    --nets GND VCC \
    --plane-layers B.Cu F.Cu \
    --clearance <floor> \
    2>&1 | tee /tmp/step1_pour.txt

(`<floor>` is the clearance the chain routes at, Step 4. Without it the pour keeps the
Default class's distance to everything, which is mostly wider than the tracks' and so
against the rule on zone clearance below. Leave it out where the board routes on its
user's own rules.)

**A pour the board already has.** A same-net pour on a layer of this run is
replaced with this run's settings, not its own. The run lists every setting
that changes under `Replaced '<net>' pour on <layers>`, and in
`JSON_SUMMARY.zone_replacements` (#1329). The usual one is the pad
connection: route_planes pours solid unless `--thermal-relief` is given, so a
designer's thermal-relief pour comes back solid, which matters on a
hand-soldered through-hole board. Before the pour, look for existing pours on
the plane nets. If the designer's pour should stay as drawn (its outline,
connection style or clearance), add `--skip-existing-zones` for that step. The
autorouter keeps a pour of a planned net on its planned layer that covers half the
board or more, and redraws one that covers less: do the same where nothing speaks
against it. If
it should be replaced but keep thermal relief, add `--thermal-relief`
(`route_plan_check --board` accepts it exactly when the board's pour on that net
is a thermal-relief pour). Then check the listed changes.

A multi-layer pour, such as `(layers "F.Cu" "B.Cu")`, is ONE zone and is
replaced only when this run pours the net on every layer it covers (#1299), so
name them all (`--nets GND GND --plane-layers F.Cu B.Cu`). If the run pours
only some of them, it prints `WARNING: ... cannot be replaced` and keeps the
old pour under the new zone. Read that line, and re-run with the layers it
names.

**Zone clearance is a MINIMUM-ALLOWED, not a target — never pass a
`--zone-clearance` larger than the routed clearance** (the one exception is a
coplanar gap with no net class to carry it, Step 2b-i). The default already
follows `--clearance` and auto-steps down to the fab floor when the pour
can't thread the densest BGA via lattice; a larger value only stops pours
from penetrating between balls/vias (human boards pour at ~0.1 for exactly
this reason). Watch the pour output for
`NOTE: <ref> (<pitch>mm pitch, <via>mm vias): no pour clearance at or above
the fab floor ... passes between its vias`: when it fires, no clearance
setting can get an INNER-layer pour through that field —
the fix is a pour on the balls' OWN (outer) layer, which connects the pads by
direct contact (the plane-drop pass then skips those vias: `N pour-covered`).
`--min-thickness` (default 0.1) matches human under-BGA pours (0.089–0.1);
leave it unless a fab demands wider minimum copper.

Do not expect `check_connected` to show the plane nets connected after this
step: the bare pour places no per-pad taps (#562; its only vias are the
thermal arrays under large exposed pads, #487), so a pad off the pour's own
layer connects only through a fanout plane drop (BGA balls, Step 1b) or the
route step's pour-launch and in-run finalize (everything else). Grade plane
connectivity after the Step 2 route.
```

### Step 1a: Route the buses (the topo bus step — EXPERIMENTAL)

**Experimental.** `awx/route_bus.py` is the topological bus router of the `awx`
research tree: it plans a bus WHOLE -- the order of every lane, which layer each
runs on, where each changes layer, both ends' fanout -- before laying any copper,
instead of routing the nets one at a time. It is still being developed and its
problems are being fixed so it always beats the A* router on a bus. **Run it only
where the user has asked for it (Step 3, "Buses"), on the buses `--find` lists,
and say in the plan that it is experimental.** On the recorded boards the step connected every bus net
with no violation of its own, and the chain after it left no net open (the tables
in `awx/README.md`, "Results" and "Measured").

**The step finds the buses itself** (`route_bus.bus_plan`), at the chain's sizes.
See what it will route first (read-only, a second or two):

```bash
python3 -X utf8 awx/route_bus.py board_step1.kicad_pcb --find \
    --clearance-ceiling 0.1 --track-width 0.1 --via-size 0.35
```

It prints each bus, in the order it routes them, with why it is one, the parts it
leaves to the router with why, and the `--bus` line that names the buses. A bus is
the nets between a BALL ARRAY and another part:

- another ball array sharing 8 nets or more (a memory bus first, then the larger);
- SEVERAL BALL ARRAYS ON THE SAME LINES (two memories on one controller), 8 nets or
  more with a ball on the same three: each is laid to the one chip and on from there
  to the next, a pair together on both halves. The way from chip to chip is a bus of its
  own in the list (`U2 -> U3 .. from chip to chip, the lines both share with U1`);
- a ROW PART (a QFN, a fine-pitch connector or FFC) no track passes between the
  pads of at the chain's sizes -- its lanes must arrive in its pins' order. Each row
  part is a bus of its own: off one face of the source those of 4 nets or more when
  one of them has 8 or more. A coarse-pitch connector (a track
  passes between its pins) and an edge connector the bus reaches on both faces
  are the router's;
- a ROW OF SMALL PARTS on one line, 8 or more (coupling capacitors, series
  resistors), each with one pad on a net of the array's.

Each source's buses are one GROUP: every bus's ends found by one search with the
arrays' fanout -- every ball of the source and of each ball-array destination
served -- and every bus routed on that field at the same time, their solves
coupled. The lanes run on EVERY copper layer, the planes' included (a run on a
plane's layer is priced, so lanes take one only where it saves a via). Before the
first bus, the differential pairs of these arrays that no bus has are led out of
them side by side, so that the lanes go round them and not the other way about.

Then ONE call routes them, on the poured board -- no `--bus`: the step routes
exactly what `--find` printed:

```bash
python3 -X utf8 awx/route_bus.py board_step1.kicad_pcb board_step1a.kicad_pcb \
    --inproc \
    --clearance-ceiling 0.1 --track-width 0.1 \
    --via-size 0.35 --via-drill 0.15 --hole-to-hole-clearance 0.25 \
    2>&1 | tee /tmp/step1a_bus.txt
```

- **Sizes:** the chain's own (Step 4's design rules), with `--clearance-ceiling`
  as everywhere in a chain, and the SAME `--hole-to-hole-clearance` the later steps pass: a bus
  routed at a looser drill floor than the chain grades at ships drill-to-drill
  violations the rest of the chain cannot fix.
  **Where a net class of the lanes asks more clearance than the board's ordinary nets**
  (a memory's own class; Step 4) pass it as `--clearance <that class's>` in place of
  `--clearance-ceiling`: the step lays every lane at one clearance, and lanes nearer than
  their class are violations. `autoroute.py` does the same.
  **Where one of the bus's arrays is at 0.65 mm pitch or finer** the step wants the
  finest via (0.25 mm, drill 0.15), and with it the clearance and track of the fab
  that drills it: `--clearance-ceiling 0.1 --track-width 0.1` on two layers,
  `--clearance-ceiling 0.09 --track-width 0.1` on more. Beside those vias wider lanes
  find no room, and the step routes the group again, up to twice. `autoroute.py`
  sizes it so too.
  **On the user's own rules** (Step 4, "Whose rules") pass `--clearance <the class's>
  --escalation board`, and as `--track-width`, `--via-size` and `--via-drill` the LEAST that
  the Board Setup allows (its minimum track, via and hole), not the class's: designers draw
  their arrays at those, whatever the class says, and at a class's 0.6 or 0.8 mm via the
  step lays the group again and again. `autoroute.py --board-rules` does so.
- `--bus SRC:DEST` (repeatable) names buses instead -- to route fewer than the
  step finds, never to add a mode or layers (there are none to add). Two chips on
  the same lines are three: `--bus U1:U2 --bus U1:U3 --bus U2:U3`. Without the third
  the halves from chip to chip are `route.py`'s, net by net, their pairs uncoupled.
- **Time and memory:** on 46 boards 1 to 7 minutes for up to 60 nets (12 and 20 on
  two), 5 to 30 for 60 to 230 in several buses (Mac minis busy with other jobs; a
  table in `awx/README.md`). Told to keep to 4 GB (`KICAD_MEMORY_GB=4`), half of
  them stayed under 1.5 GB, all its processes together, and none took over 4.4;
  left to itself it goes by the memory that is free, with the same result. It uses
  four threads a bus at most, and the buses of one group run at the same time. Its progress is in
  `<out stem>.bus/events.jsonl` as it runs, one JSON event a line (the
  captures, the search of the group's ends as it goes, each bus's solve, loop and
  lay, each bus's grade): `tail` it rather than wait on the log.
- **In a GUI plan (the AI tab's RESULT)** the step is
  `{"action": "bus", "buses": ["U1:U2", ...], "params": {...}}`: omit `buses`
  for the buses the step finds (the CLI's bare call), and carry the sizes and
  options as params (`clearance_ceiling`, `track_width`, `via_size`,
  `via_drill`, `hole_to_hole_clearance`, `fanout_track_width`). The
  GUI runs it on its Bus tab as the CLI's own command, in a child process, and
  applies the output to the board before the next step; it goes where Step 1a
  goes in the chain.

**Every ball of a bus array leaves the step served** -- escaped, dropped to its
plane, or strapped: the group's search lays every ball of the source and of each
ball-array destination with the buses, so `route.py` is never left a bare ball
inside a field the lanes fill (it cannot reach one: "boxed in by static
obstacles", no rip or retry authority applies). Do NOT run `bga_fanout.py` on a
bus's arrays after the step; the parts no bus touches are fanned out whole with
`bga_fanout.py` before `route.py` (Step 1b), as always. The group's log
(`<out stem>.bus/SRC-DEST.bus/group.log`) says what the search served (`EVERY OTHER BALL READ
BACK OFF THE DRAWN COPPER: .. of .. joined`); check the BOARD it hands on all the same
(`walled`, below).

**What it hands on, and how to check it.** Its log grades the board once for each
group of buses -- `route_bus: the group's ends left N open, drc N, N walled on the
board` -- and each bus where its process ends: `U2: exit 0 after 43 s -- BUS U1->U2
K=.. lanes=../.. vias=.. ... | on the board: ... connected=1 drc=..`. A step that
laid a group again, from the next best of its plans, at finer sizes or because its
lanes had shut a pad in, has
such lines for each time: the last ones count.
A line `group ends: START .. ENDED BY AN ERROR` is a fault of the step itself, not of
the board: the best of its other starts is laid, or nothing where every start fell
over. Say so in the report, with the error's words (`autoroute.py` has them in the
step's one line).
`<out stem>.bus/summary.json` names every bus, and each `buses[].summary` every net
routed and every one refused, with why. It exits 0 whenever
it writes OUT (#1738): the bus handed on routed, connected and clean, or OUT
the board as it came, when the rest of the chain routes the whole bus with A*.
Carry on from OUT either way -- it is not a chain failure, so the plan file's
`set -e` (Step 9) does not stop there. Read which it was from the summary's
`exit`. It is the WORST bus's status (the
max over every bus the step routed, each source's group on the board the group
before handed on): 0 every bus handed on routed; 1 one or more came through as they came,
while OUT may still carry the others routed (protected and locked); 2 the
step's own check refused a bus (the turn back failed, its pull pads were not
found again) and handed it on as it came. So read each bus's own status in
the summary's `buses[].exit` (with `--bus` or the buses it finds; each
`buses[].summary` is that bus's record) before deciding what the rest of the
chain must route. The process exits non-zero only when it wrote no OUT: 2 for
a usage error (a part the board does not have) or a `--src`/`--dest` bus whose turn into the
flow frame failed, any other code otherwise. Its routed nets are **protected**
in OUT's `.kicad_pro` (#521): later steps route round them and will not rip
them. So:

- the fanouts of the OTHER parts (Step 1b) exclude the bus's nets -- read
  them from `kicad_routing_tools.protected_nets` in OUT's `.kicad_pro` and
  pass each as `"!<net>"` in `--nets`. A QFN/QFP a bus ends on is one of those parts:
  the step laid its bus's pins alone, so its other pins still get `qfn_fanout.py`,
  the differential pairs' nets left out too (the pair step starts from the pins);
- the cap pass (Step 1c) runs once after those fanouts, with `--near <the ball
  arrays you fanned out yourself>`, and not at all when the bus step served every
  array: it laid its field round the passives where they stand, and a part moved by
  such an array can close the way out of one of its escapes;
- `route_diff.py` (Step 2a) gets only the pairs the bus did NOT hand on:
  a multipoint pair (a DDR clock to two channels and its termination parts)
  is no bus lane, unless it is one of the lines that go on from chip to chip (a
  strobe two memories share), and the bus's own pairs are already routed. The step has led
  the others out of its arrays side by side, before it laid a bus, and `route_diff.py` goes
  on from there: no fanout for them. (One it could not lead out so is in the summary's
  `pair_teeth_left`; the autorouter takes its escapes up and fans its balls out again as a
  pair. No command does that for a plan, so read whether it coupled.);
- `route.py --nets "*"` finishes everything else, as always, but **with no plane
  forbidden**: the lanes cross the planes, and the step hands on balls whose only
  way out does, so a `-1` leaves such a ball no way at all. From the pair step on,
  each `-1` of the cost vector becomes 3.0 (the fanouts keep it: R17), and in the
  all-nets step and its laps a ground plane costs 6.0, a layer of supplies alone 2.5;
- each lap after the all-nets step (Step 2d) also takes `--rip-existing-nets '*'`:
  it may take up any copper the chain laid, never the protected lanes.

Check, besides the BUS line: `check_connected.py` on OUT, and its PLANES: the log's
`route_bus: pours cut by the step: ..` names each pour its lanes left in pieces
(the summary's `pours_cut`); the route step joins such pieces, so look at them
again after it. A group's line that counts pads `walled` is explained by the lines
`WALLED IN by the step ..` before it: balls and pads (not the bus's) that no later
step can reach past the locked lanes. Report those nets as open, do not spend
`route.py` rounds on them.

**The step left lanes open?** It has gone down the fab ladder by itself
(`--escalation`, default `fab`), so the nets it names are for the rest of the
chain: `route.py --nets "*"` routes them round the locked lanes. To see why one
stayed open, run the step again with `--keep-work` and read
`OUT.bus/SRC-DEST.bus/`: `group.log` (the search: what it left out, the ends
it found), and in the bus's `solo/DEST/bus.bus/run/r1/` (`neg/DEST/...` in a
group of several) `loop.log` (each loop round's audit counts and cuts) and
`loop/pN.audit` (every finding: lane, layer, how far short of its bar, against
what, at which point). Name it in your report with that cause. (`--rounds`,
`--feedback-rounds` and `--round-edits` of older recorded chains are taken and
do nothing.)

**Known limits (it is experimental):** the step matches no length: a board with length
rules is told so rule by rule (`NOT obeyed by the bus step`), and the finishing
command matches them at the end, once it has taken the lanes' locks off; a pair stands as far apart as its net class
asks only where that is more than the step's own spacing (0.24 mm centre to centre
at 0.1 mm track and clearance), a class that asks less gets the step's, so state
it where impedance matters; coarse-pitch connectors and an edge connector the bus
reaches on both faces are left to the router (`--find` names them); a small pour on
a routing layer can be cut, as above. None of these is a reason to skip it: what it
refuses or leaves open goes back to the A* chain as it came.

### Step 1b: Fanout U9 (PGA120) - All Non-Plane Nets
Generates escape routing for ALL nets on the component EXCEPT those that the
planes step will handle. This ensures every signal net gets fanned out,
avoiding `--no-bga-zones` workarounds during routing.

**Important:** Use `"*" "!GND" "!VCC"` to fan out all nets except the power
plane nets. Do NOT use `"/*"` alone, as it misses nets with non-hierarchical
names like `Net-(U9-Pad1)` which would then require `--no-bga-zones` to route.

On a 4+ layer board also pass every copper layer with `--layers` (default is
F.Cu B.Cu only) so inner balls can escape, and forbid the poured **inner**
layers with a negative `--layer-costs` entry so the escapes stay off them
(Step 10 rule 3). **Not the first `--layers` entry** — the top escape layer
cannot be forbidden, and a negative cost there is refused outright. Drop
`--layers` only for true 2-layer boards, as this example does: its two layers
ARE the default, and both carry a pour the fanout must escape onto anyway.

python3 -X utf8 py_router/bga_fanout.py board_step1.kicad_pcb \
    --component U9 \
    --nets "*" "!GND" "!VCC" \
    --output board_step1b.kicad_pcb \
    2>&1 | tee /tmp/step1_fanout.txt

**Then check the `JSON_SUMMARY` line: if `failed > 0`, balls were dropped — retry
before continuing.** First confirm every copper layer the board has is available
to the fanout — on a 4+ layer board that means `--layers`, and on a 2-layer board
like this one the default already is both; then re-run with
`--clearance` at the manufacturing floor (e.g. `--clearance 0.1`), which fixes the
common case (an 0.8 mm-pitch BGA can't fit a track between balls at 0.2 mm). If still
short, add the fine-pitch escape via and/or a smaller `--track-width`. Only proceed
to Step 2 once `failed == 0` (or the remaining `unescaped_nets` are understood and
accepted). In a chain spell that floor `--clearance-ceiling` (#1529): a bare
`--clearance` does not lower a net class the dropped balls sit in.

**On a board with differential pairs, also the crystals of the chips you do NOT fan out.** A
fan-out lays the lines of its chip's crystal, and the line of a radio pin, whole before it leads
out the first pin. The lines of a chip that needs none (Step 3) are laid by the route step, first of
all its nets, but after the pairs of Step 2a -- and a pair went between the crystal and its chip, so
that the crystal's lines dived under it. So ask the fan-out of such a chip for those nets alone,
here, with the others and before the caps:

python3 -X utf8 py_router/qfn_fanout.py board_step1b.kicad_pcb --component U3 \
    --nets "XIN" "XOUT" --width <track> --clearance-ceiling <floor> \
    --output board_step1b_u3.kicad_pcb

`lines_first.with_no_fanout(pcb, [every part you fan out])` lists the chips and their nets by the
record (Step 4.5 of `/find-high-speed-nets`). Go on from its board where `whole_lines` in its
`JSON_SUMMARY` names every net you asked for; where it names only some, run it again from the same
board with those; where none, leave it out. (`autoroute.py` does the same.)

### Step 1c: Optimize Decoupling-Cap Placement (on a board with a BGA/PGA: run ONCE after ALL fanouts — issue #130)
Nudges decoupling caps near the BGA off the foreign-net fanout vias (the
`PAD-VIA` violations #130) and pulls each pad toward its nearest same-net
ball. Each decoupling cap stays by the supply pin it serves: it ends within
2 mm of one, or no farther from it than it stood. Run it on the fully-fanned
board — after the LAST fanout, **before** signal routing. Use the
**same `--clearance`** you gave the fanout / your DRC floor — that's the only
setting that matters (it reads each via's real size from the board). Here
`--clearance` is a CEILING (#768): every net class is priced at
`min(class, value)` and the output project's classes are clamped down to it, but for a
class that asks more than the board's ordinary nets (Step 4), which keeps its clearance.
On the user's own rules (Step 4, "Whose rules") omit it, so each pair is priced
at its own class, and pass `--no-fix-drc-settings`.

python3 py_placer/place_fanout_clearance.py board_step1b.kicad_pcb board_step1c.kicad_pcb \
    --clearance 0.1

A cap named on the `Farther than 2 mm from the supply pin it serves` line had no
clear place nearer: say so in the report, with its distance.

When placement left a floorplan intent, add `--intent <intent.json>`: the pass
then holds the intent's decap limits (`decaps.max_distance_mm`,
`decaps.max_pin_distance_mm`) in place of the 2 mm, no worse per claim (#1067),
and prints the decap grade before and after. Clearing foreign copper still comes first: a cap
whose every clear pose breaks a limit is moved anyway, and the claim it broke
is listed under `Decap limit broken to clear foreign copper`. When the pass
broke a claim or left a cap grazing, it also runs without the gate and keeps
whichever ends with fewer unresolved grazes, then fewer decap claims made
worse. Either way a broken decap is named, never silent.

It prints `Moved N cap(s); resolved R/V initial violations; K unresolved`, plus
`(F freed by via-nudge)` when the #313 last resort moved a via to free a boxed
cap. **resolved** means "was grazing at the seed and is clean now", counted at
the END of the pass, so it credits both the cap move and the via-nudge (#746).
Any **unresolved** caps are still grazing foreign copper — a via, a track, or a
component pad. This pass cannot move them further; where the copper is a BGA's
fanout, re-fan that BGA with them held (below). A
`Re-grazed by this pass's own connector copper:` line names the subset that
was **clean before the via-nudge and is grazing after it** — copper this pass
drew, not copper the board arrived with. Those caps are in the unresolved list
too, so treat them as you would any other; the extra line says where the
copper came from. Grade with `check_drc.py` before acting: the repair pass
deliberately over-blocks a track on a layer the board never declared, so some
of these grade clean and some are real. By default (`--cap-prefix C,R,FB`) it moves 2-pad
**caps, resistors and ferrite beads** near a BGA (RN-style arrays auto-excluded since only
2-copper-pad parts move); it never overlaps parts, and moves nothing when
nothing collides. That zero-move run still WRITES the output project (#769):
given `--clearance`, the net classes are clamped down to it, and the size
floors follow only the copper the pass laid or moved (a #313 via nudge), so a
run that moved nothing lowers no size floor (#1578). `--no-fix-drc-settings`
writes none of it and carries the input's project through as it was. Feed `board_step1c.kicad_pcb`
into the next step. **With multiple BGAs, run it ONCE after the LAST fanout,
not after each.** The pass is board-global — it reads every via on the board
(`for v in pcb_data.vias`) and the balls of every BGA footprint that a cap's
pads may share a via with — so a single late run already sees every constraint at once. Per-BGA
runs are not equivalent, in two ways:
- **Displacement compounds.** Each cap's seed is wherever it sits on the board
  it is handed (`seed_x, seed_y = fp.x, fp.y`), and the budget
  (`--max-displacement` 2.0, growing ×1.5 to `--max-displacement-cap` 3.0) is
  measured from THAT seed. A second run re-seeds at the already-moved position,
  so a cap can drift ~2× the cap budget from where it started, and "move as
  little as possible" becomes minimal-from-the-moved-spot rather than from its
  real seed.
- **Moving caps changes later fanouts.** Cap pads are in the escape router's
  obstacle map (foreign pads + existing copper + vias), so tidying after BGA1
  hands BGA2's fanout a different obstacle field — different escapes, different
  vias, and then different cap decisions.
The two orders usually converge anyway (decoupling caps cluster around their own
BGA, so BGA1's caps are rarely in BGA2's escape field), which is why per-BGA was
long treated as interchangeable. Once-after-all is the default because it cannot
compound and costs one step instead of N.
Verify with `check_drc.py board_step1c.kicad_pcb -c 0.1` (PAD-VIA count drops).

**If this step leaves a cap/resistor in DRC with a BGA's fanout copper, try
re-fanning that BGA with the part held** -- the loop `autoroute.py` runs itself
(#1521). Read `check_drc --json` on this step's output: an unaccepted `pad-via` /
`pad-segment` item on a 2-pad C/R/FB part, against a via or track of a net of
that BGA's balls. A `short: true` item always qualifies; a graze below the
clearance does too. Re-fan that BGA from the board it was fanned on, holding
those parts: add `--immovable-refs <REF ...>` to the fanout command you kept. If it
now drops balls, go on to the rungs of its retry ladder you had not tried (holding
parts can drop balls a rung escaped before, and `--escape-method dogbone` may escape
them), but do not lay a rung again that you had laid and that was beaten: it has won
no second round, and on a large array each takes minutes. Replay every later fanout unchanged,
and run this step again. The fanout then keeps its vias and escapes off the held
parts and drops a ball it cannot escape instead (the route step routes it from
the bare ball). Grade both boards with `check_drc` and keep the one with fewer
shorts, then fewer DRC items on those parts, then fewer dropped escapes; say
which you kept and why. One round: do not repeat the loop for a part that only
got stuck after the re-fan.

### Step 2a: Differential Pairs (only if any were detected)
The most constrained routes claim their channels first. Add `--impedance <ohms>`
for controlled interfaces (USB/Ethernet/LVDS/balanced RF, from
`/find-high-speed-nets` or `/identify-diff-pairs`). The pours from Step 1 do not
block these — pours are never obstacles; the fragility field only prices paths
that would sever them. Pairs may peel far-apart terminal pads off the coupled
chain and report them in `single_ended_followup_nets`; the Step 2 route finishes
those, so do NOT exclude the pair nets there.

python3 -X utf8 py_router/route_diff.py board_step1c.kicad_pcb board_diff.kicad_pcb \
    --nets <pair globs, e.g. '/usb/*'> \
    --track-width 0.1 --diff-pair-gap 0.1 --clearance-ceiling <floor> \
    --via-size <via> --via-drill <drill> \
    --layers <ALL copper layers> --layer-costs <1.0 signals / -1 every poured INNER layer> \
    [--impedance 90] \
    2>&1 | tee /tmp/step2a_diffpairs.txt

(No diff pairs on the board? Skip this step and feed `board_step1c.kicad_pcb`
straight into Step 2b / Step 2.)

### Step 2b: Impedance-Controlled Single-Ended Nets (only if any were found; runs before the Step 2 signal route)
ONLY when `/find-high-speed-nets` reported single-ended controlled-impedance nets
(DDR SSTL = 40 ohm, a line the designer asks an impedance for). Route them in their own
`--impedance` pass, after diff pairs and BEFORE the general signal route, so they
claim a clean, short, direct channel at the stackup-derived width. Requires a real
stackup (run `/recommend-stackup` first if the board has KiCad's default). A radio
line is none of them: it is on record, and every step lays it by that.

python3 -X utf8 py_router/route.py board_diff.kicad_pcb board_step2b.kicad_pcb \
    --nets CLK50 --impedance 50 --layers F.Cu \
    --clearance-ceiling <floor> --no-bga-zones \
    2>&1 | tee /tmp/step2b_impedance.txt

### Step 2: Route ALL Nets — plane nets included (#562)
Routes every unrouted net, **including the plane nets poured in Step 1** —
`--nets "*"` with no plane exclusions. Plane-net pads connect by welding
into the pour (pour-launch anchors, on by default), not by re-routing the
net as a track web, and the run **finishes with the plane finalize**: the
plane-repair engine (pad taps + region joins), the plane-copper cleanup,
and the KiCad-oracle exact-fill verify/reconnect all run IN this step, with
any stubborn oracle links joining the run's own final reconciliation. There
is **no separate plane-repair step anymore** — `repair_planes.py`
remains only for repairing a board outside this chain. Exclude only the
single-ended impedance nets already routed in Step 2b (`"!CLK50"`), so the
bulk pass cannot re-route them off their controlled width. The pours don't
block the router, and the fragility field makes plane-severing paths
expensive, which is what keeps them intact through this step.

**One step for every net that is still to be routed.** `route.py` plans the
nets of a run TOGETHER before it lays one (`docs/planning-together.md`): each finds
its way with the others' in view, and where two
want the same ground they settle which of them goes under. It sees the nets of
its own run and no other. So never split them by function, by bundle or by
region into several route steps: each step would take the ground the next one
needs, blind to it. Measured on a six-layer backplane whose chain routed its
nets in a dozen bundles: 8 nets open. One step for all of them leaves none: at the
0.3 mm tracks of the chain's first bundles in twice its time, at the 0.15 mm of
its last ones in a fifth of it.
The exceptions are named where they arise: the impedance-controlled nets of Step
2b, the groups a clearance rule keeps apart (Step 4d), and a pass over the nets a
step left open (Step 2d), which goes by `--nets "*"` again. (`route_diff.py`'s
pairs are routed before it, one after another, as before.)

**Pass the plane nets in `--power-nets` with widths** (e.g. `GND 0.3`): the
finalize's taps and welds size their copper from the power-width channel.

For boards with BGA/PGA components, use `--no-bga-zones` to allow the router
to find alternative paths through the dense pin area (even when fanout was
done, some paths may require this). Use `--max-ripup 5` for difficult
2-layer boards.

**If the finalize reports `Pads still unconnected` on fine-pitch (BGA/QFN
≤0.5 mm-pitch) pads, re-run this step in this order — cheapest first:**
1. **Smaller via** — drop `--via-size`/`--via-drill` toward the fab's
   fine-pitch escape via (e.g. `0.30/0.15`), never below the fab via floor.
   A boxed ball usually fails because the tap via can't fit beside it.
2. **Then finer grid** — drop `--grid-step` (e.g. `0.05 → 0.025`), not
   below the board's minimum feature: a 0.65 mm-pitch escape can be a
   grid-resolution limit, not a width one.
(BGA plane balls under a dropped part should already carry fanout-time
plane-drop vias (#424), so this retry is rare.)

> **Do NOT pass `--max-iterations` (#529 dynamic iterations, default on).**
> The router self-budgets: full searches automatically earn +1×base
> extensions while the search's heuristic keeps approaching the target, up
> to a 1e7-iteration ceiling — a genuinely hard net gets far MORE than the
> old `--max-iterations 1000000` advice ever gave it, while hopeless
> searches stop early. A net that still fails after an
> `"dynamic iterations (#529): search extended to N"` log line is a
> capacity problem (rip-up, clearance, layers), not a budget problem.
> (`KICAD_DYNAMIC_ITERATIONS=0` restores the legacy static caps for A/B.)

python3 -X utf8 py_router/route.py board_step1c.kicad_pcb board_step2.kicad_pcb \
    --nets "*" \
    --no-bga-zones \
    --max-ripup 5 \
    --power-nets GND VCC <other PWR...> --power-nets-widths 0.3 0.4 <W...> \
    --clearance-ceiling <floor> --track-width <signal track> --via-size <via> --via-drill <drill> \
    --layers <ALL copper layers> --layer-costs <1.0 signals / -1 an INNER layer with a ground pour / 2.5 a split layer, or any inner one of supplies alone / 3.0 a solid outer pour, 1.5 on a 2-layer board / 1.0-1.5 a highway> \
    2>&1 | tee /tmp/step2_routing.txt

Give the `--layer-costs` line whenever Step 1 poured a solid plane: omitted,
`route.py` prices an inner layer whose pours cover half the board itself (3.0
where a ground is among them, 2.5 where they are supplies' alone), which keeps
most signals off the planes but forbids none of them the first pass. Order
matches `--layers`; **-1 on an inner layer with a ground pour in this first pass**,
2.5 on a split/route+pour layer and on any inner layer whose pours are supplies'
alone, in every pass, 3.0 on a solid outer pour, 1.0–1.5 on highway layers, 1.0 on
F/B. On a 2-layer board with its ground on B.Cu pass `1.0 1.5`, as `autoroute.py`
does (measured: "Dense 2-layer boards: rebalance layer costs"). On dense boards use the measured-optimal pricing from Step
2c instead (GND plane 6.0, bus highway FREE; a rail pour is 2.5 there too).

**Signals keep off the ground planes on this first pass (#1522).** A
negative cost forbids track copper on the layer (the pour stays an obstacle
and through-vias still span it), so every ground plane stays a whole
reference. (An inner layer whose pours are supplies' alone is not shut to this
step: 2.5 in every pass. A track cuts such a pour, and the step that laid it joins
what it parted; shut, the layer leaves the signals of a 4-layer board the two
faces. The fanouts and the pair step do keep off it, with -1.) The rule is a soft
one across the chain: a later pass over the
nets this one leaves open (Step 2d) may cross the planes, at a positive
price: 3.0, or Step 2c's 6.0 on a GND plane. A plane then carries only what
could not route without it, which is the rule `autoroute.py` follows.

**Two prices, deliberately, and this is the one to start from.** (On an inner
ground plane either is the price a later pass crosses it at; the first pass
forbids it, above.) 3.0 is #185's
screened value and what this general chain passes; Step 5a-tuned and Step 2c
measure 6.0 and are the recipe to switch to when their gate selects them.
Neither is "the" number: what both say is that the solid-plane layers must be
several times the signal layers, and 2× already achieves the effect the rule
exists for (see the #185 figures below). Step 10 rule 8 does NOT settle this
one — it ranks the pour TOPOLOGY (outer floods vs inner-only, fragility, rail
co-pours), not the price — so the price follows whichever recipe that gate put
you on, and nothing in this file ranks 3.0 against 6.0 by measurement.

**A split layer has one price, 2.5, on both tiers.** That note is about solid
planes. 2.5 is what Step 5a-tuned's STANDARD map and Step 2c's bundle carry.
(`autoroute.py` asks at its finer sizes: it has the plan of that pass made with the
layer shut and with it open, and takes the one whose `Plan:` line leaves fewer nets
out; with as many it stays shut there. Yours may do the same where a net is open: both
plans stand in their logs within seconds, and the pass whose plan is the worse one can
be stopped.)

(When Step 2b ran, exclude its impedance nets, e.g. `--nets "*" "!CLK50"`, and
route from `board_step2b.kicad_pcb`.)

This produces the routed board, which the laps of Step 2d and the finishing command
go on from. The finalize's `JSON_ORACLE` line reports the KiCad-verified
plane-completion verdict for the run.

### Step 2c: Tuned route parameters (a screened bundle)

A 15-board screen (2026-08-17) measured a bundle of these parameters as
dominant over each board's naive parameters — total KiCad
post-refill unconnected 62 → 23 across the corpus at **equal total wall
time** (better first-pass arrangement repays the extra search in saved
rip/retry churn). Apply it whenever the board is dense enough that any
fanout or escape is contested; on trivially-open boards the defaults are
fine. That 62 → 23 is the BUNDLE's figure, not any one item's, and the
bundle as screened also carried `--direction-preference-cost 5`, which has
since been reverted (item 2). It was screened when a bare `--clearance` capped
every net class, which is what `--clearance-ceiling` does now (#530) but for a class
that asks more than the board's ordinary nets, so item 1 spells it that way.

1. **Strict small features** (the single biggest lever on packed boards —
   lane pitch is quantized by track+clearance, and a 0.1 grid cannot
   express a 0.28 pitch at fat features):
   `--track-width 0.0762 --clearance-ceiling 0.0889 --via-size 0.25
   --via-drill 0.15`
   The route-wide via belongs to the bundle (Step 4, "Fine-pitch escape VIA").
   The fab-floor clamps pin track/clearance/via UP automatically (with a
   warning) on boards whose layer count can't take them, and the ceiling
   with them, so it lowers no net class below that floor — those four never
   ask for a size the fab cannot make. What the board itself declares below
   the floor (a net class, a pad clearance override, a `.kicad_dru` rule)
   stays in the output project as declared. The clamp is the PHYSICAL
   fab floor: an explicit size is never pinned up to the `--fab-tier` floor
   or the board's own minimums. **This item is for aspirational rules only**
   (Step 4, "Whose rules"). The `.kicad_pro` floor writeback then lowers the
   output project's floors to the copper routed, so KiCad and `check_drc`
   grade the board at the floor it ships with -- which is the intent there,
   and is also exactly why a board below its authored floors grades clean.
   What the writeback lowered is disclosed by route.py's `Design rules [...]`
   line and counted by `check_complete.py` (per floor, against the recorded
   `fab_floor_origin`, or `--authored-from <input>`). On the user's own
   rules, skip item 1: route at the board's own rules with
   `--escalation board`.
   **EXCEPTION — `--hole-to-hole-clearance` does NOT clamp**: route.py
   board-derives h2h only when the flag is OMITTED and honors an explicit
   value verbatim, while `check_drc` pins its grade UP to the board's
   `min_hole_to_hole` — so an explicit 0.2 on a 0.25-constraint board
   routes real, graded drill-pair violations (verified in code by two
   independent plan audits). Pass the BOARD's own `min_hole_to_hole`
   (from `--design-rules`), or omit the flag and let route.py derive it.
   A `.kicad_dru` `hole_to_hole` rule needs no flag: every step raises its
   distance to the most the rules ask of any via, and names a rule it cannot
   hold so (one about a net, a class, a part or an area).
2. **Direction preference: leave it at the default and do not pass 5**
   (`--direction-preference-cost`, default: 250). #663 moved the default to 5
   on a corpus screen whose image had no KiCad, so every oracle leg was a
   no-op. Re-screened with KiCad live (sets 1-5, 75 boards per arm, one
   commit), incomplete nets / real DRC were 5 → 95/58, 25 → 116/57,
   50 → 117/62 and 250 → 89/43, and the default went back to 250
   (aaa60331). 25 and 50 are worse than either end, so do not split the
   difference. Much higher (5000) gives strict H/V lanes but starves dense
   boards -- a dense-corpus finding; on 2-layer through-hole bus boards
   2000-4000 starved nothing and the defaults left nets open (Step 8).
3. **Layer pricing** (order matches `--layers`): GND solid-plane layer
   **6.0** (on an INNER plane, the later passes' price: the first pass
   forbids it, Step 2); rail/split pour layers **2.5**; F/B and free routing layers
   **1.0**; and leave the board's **bus-highway layer at 1.0 even if it
   carries pours** — the inner layer adjacent to the largest BGA that its
   widest bus needs (orangecrab: In2, the RAM highway; pricing it cost
   completions every time it was tried).

### Step 2d: Guided iteration + endgame (dense boards)

When Step 2 leaves failures on a dense board, do NOT hand-tune — iterate:

```bash
# each pass re-attempts only the failed/open tail (connected nets
# gate-skip), with rip authority against the settled board
python3 -X utf8 py_router/route.py board_step2.kicad_pcb board_iter1.kicad_pcb --nets "*" <the Step 2 flag string, verbatim>
python3 -X utf8 py_router/route.py board_iter1.kicad_pcb board_iter2.kicad_pcb --nets "*" <the Step 2 flag string, verbatim>
```

**"The Step 2 flag string" means the exact one you ran**, copied from the
Step 2 command you emitted (or from `cmd_timing.jsonl` / the journal entry for
that step) rather than reassembled from the ladders above -- Step 2 is built
from several conditional blocks, and a flag that differs between passes makes
iteration N incomparable to N-1, which is the one thing this loop depends on.
The one environment variable to carry is the DENSE map's, where you set it
(Step 5a-tuned, item 1). **The one change is in `--layer-costs`**: each
ground plane's `-1` becomes its positive price (Step 2), since these
passes route what the first left open and may cross the planes.

Two iterations are near-free (measured: the tuned corpus run with 2
iterations baked in cost +1.5% total time) and historically descend
frontier boards 25→15 over 3–5 passes — so bake two passes into every
plan, dense or not, each behind the stop test below. The near-free property DEPENDS on the Step 5a-tuned
density gate: connected nets gate-skip, but each pass still re-oracles
every pour, so big carve-free outer floods on a small board turn "free"
iterations into 100 s+ passes (one measured 428 s chain; 88 s with
the same iterations after the flood was removed).

**The stop test: lap only when a lap can change something (#1597).** A lap
re-routes the nets the step before it left open, with the same flags, so:

1. **Before the first lap, run `check_reachability` on the failed pads**: the
   pads of each net in `failed_single` and `open_single` (for a multipoint
   net, the unconnected pads `failed_multipoint` lists), e.g.
   `python3 -X utf8 py_tools/check_reachability.py board_step2.kicad_pcb --pad U1.1`.
   It sets the routing aside and grades the placement. **Do not lap for a pad
   it calls CAGED** (exit 1): the cage is pads, parts, rule areas or locked
   copper, which neither a lap nor `--rip-existing-nets` moves (a rip lifts
   tracks and vias; the pads stay). Take that net to **A boxed-in net**
   (after Diagnose and Retry) and to placement. When every failed pad is
   CAGED, run no lap. INCONCLUSIVE (exit 3) is not CAGED: the throat is
   inside the raster's resolution even after the tool's own refinement, so
   lap for it, or re-measure on a small `--view` at a finer `--step`. Measured on a test board: a pad ringed by four signal
   pins came out of two laps and the rip route.py's Hint named with the same
   failed set and the same copper, while a pad reachable only over the
   priced planes (PASSABLE) was routed by the first lap.
2. **Run the second lap only if the first changed something**: its failed
   set (`failed_single` + `open_single`) or its copper (segment and via
   counts) differs from the step before it. A lap that changed neither
   starts the next one from the same board with the same flags.

The `<board>_plan.sh` (Step 9) carries the laps that passed this test.

Then two endgame signatures:

- **A net walled by its own protected diff partner** (`no rippable
  blockers` naming the partner): the #521 override — name BOTH members
  EXACTLY with `--nets P N --force-reroute`, then one more all-nets
  iteration (override passes may pay off one pass late). Run it with
  **`route_diff.py`** so the pair comes back coupled: `route.py` routes
  single-ended and would de-pair it (#1399).
- **Bare-ball / island signatures** are now handled automatically
  in-engine (bare-ball fanout rescue incl. the cap-move, per-island
  stitcher) — if a net still ships bare, check the rescue log lines
  before reaching for manual surgery.

When the all-nets passes stop descending and you switch to SCOPED laps (a few
named nets per call), five lessons from run 32 (#1039) apply. That run spent
about 190 scoped laps, and most of the waste traced to these:

1. **Carry the poured nets in `--nets`** on a board with pours (`--nets /D2
   GND`). Without them the finalize excludes the pours, but the improvement
   gate still counts the plane pads the lap cut (#1032).
2. **Rip the named blocker alone.** For each failing net, rip only the rail or
   protected pair its `Hint:` names, in its own lap, with that rail's
   `--power-nets` / `--power-nets-widths` in the same call. Name a protected
   pair exactly (`/IO_Banks/Z6_P`). This rung sits between "rip set" and
   "grid". In run 32 it took the oracle joins from 27 to 21.
3. **One `'*'` pass before concluding a plateau.** After a round of scoped
   laps accepts nothing, run one whole-board pass from the best board. It took
   run 32 from 21 to 19.
4. **Check the lap's own `CMD:` line** for the intended nets, rip set and grid
   before judging the lap. Run 32 had 24 laps whose grid value landed in the
   rip set, and all 24 read as a fake plateau.
5. **Never expand a recorded argv unquoted.** Use a bash array or `set -f`, so
   `--nets *` is not globbed into file names, and read the recorded argv back.

Each rule above was measured in a recorded run; the stop rules they feed are
`.claude/skills/plan-pcb-placement/SKILL.md` §5.

#### Octolinear smoothing is ON by default -- leave it alone

`route.py` collapses grid-A* staircase micro-jogs into octolinear shortcuts
(#536) at the end of every route step, by default. Do not disable it, and do not
try to schedule it onto one step.

It was briefly defaulted OFF, on the theory that smoothing mid-chain removes the
staircase slack a later step's rip-up/rescue needs. Two boards supported that
(cubesat_backplane 10 -> 2 incomplete nets, spartan6_6layer 12 -> 7). A corpus
A/B refuted it -- one commit, 147 boards, only the knob differing:

| smoothing | incomplete nets | per board |
|---|---|---|
| ON (default) | 129 | 0.878 |
| OFF | 149 | 1.014 |

Turning it off costs ~20 nets: 34 boards worse, 10 better. Even spartan6, one of
the two boards that motivated the change, measures ON=6 OFF=9 there. So
smoothing is not starving the later passes -- on balance it helps them,
presumably by freeing corridor space.

`--no-smoothing` exists for A/B only (`KICAD_SMOOTH_ROUTE=0/1` overrides either
way). The lesson worth carrying: a two-board result is not a default change.

A route step that is the last of its chain, or run by hand, also ends with the last
look at the tracks it laid: the stairs the smoothing left round a fine-pitch part go,
each track ends in the middle of its pad or via, and none is left at an odd angle
(`last_look` in `--json-out`; `odd_left` there are those with no clear way at 0, 45 and 90).

### Step 3 of the example chain: Finalize Planes — GND Return Vias (high speed tier or above)
Step 10 rule 10 says when this step runs; below that tier the chain goes from
the Step 2 route to the finishing command. When it runs, re-run `route_planes` with the SAME
nets/layers as Step 1 plus the via flags: an existing same-net zone on the
target layer is REPLACED in place (CLI default), and `--add-gnd-vias` places
return-current vias that adapt around the now-finished signals — the old
"stitching vias placed early block a diff pair's only channel" concern (#56)
is why these vias run HERE and not at the Step 1 pour. BGA plane balls
already carry their fanout-time plane-drop vias (#424), so this step needs
no tapping under a dropped BGA. It cannot rip anything either: the pour
places no taps, so `--rip-blocker-nets` is gone from `route_planes`. (For
the record, the measured failure mode of ripping here was routed signals
lost for tap pads the drops already serve. Reconnect anything a chain does
leave open with a follow-up `route.py` pass naming them,
using the same parameters as Step 2.)

**A return via needs GND on a second layer.** A via connects nothing unless it
joins two layers of its net, and the closing `route.py` removes one that does
not (#1166). A return via gets its layers from GND's pours: the placer keeps it
off the net's own tracks and pads. So with GND poured on one layer, the STANDARD
map's GND, `--add-gnd-vias` warns and places none; with GND on two or more it
takes only a site inside two of those pours. A pour from an earlier step counts.
Whether to pour GND on a second layer for them is a plane-map decision for the
user, not something this step can settle.

> **Note to user:** GND return vias improve signal integrity for high-speed
> signals. Based on the speed analysis, this board has [speed_tier] signals,
> so `--gnd-via-distance` is set to [X] mm. Let me know if you'd rather skip
> this step.

python3 -X utf8 py_router/route_planes.py board_step2.kicad_pcb board_step4.kicad_pcb \
    --nets <the Step 1 nets> \
    --plane-layers <the Step 1 layers, GND on two or more> \
    --add-gnd-vias --gnd-via-distance 2.5 \
    2>&1 | tee /tmp/step3_planes.txt

python3 -X utf8 py_router/route.py board_step4.kicad_pcb board_step4b.kicad_pcb \
    --nets <the Step 1 nets> \
    --power-nets <the Step 2 power nets> --power-nets-widths <the Step 2 widths> \
    <the Step 2 sizes> \
    --layers <ALL copper layers> --layer-costs <the Step 2 vector> \
    2>&1 | tee /tmp/step3_finalize.txt

**The second command is not optional and not a formality.** A chain that ends
on a bare `route_planes.py` re-pour ships a board whose welds, taps and
oracle-exact fill nothing verified — "a PLAN ERROR, not a tuning choice", as
the end-every-chain-on-`route.py` rule below puts it, and what Step 10 rule 10
means by "when it runs, the chain still ends on `route.py`". The GND-via pass
cut the pours it just stitched; only `route.py`'s in-run finalize repairs them.
**Carry Step 2's `--layer-costs` and `--power-nets` into it**: it is a
signal-routing step like any other, so the MANDATORY-layer-costs rule applies
(without it the finalize's own reconnects cross the pours at cost 1.0), and
`--power-nets` is where the taps and welds get their width. Pass it WITH its
`--power-nets-widths`: `route.py` applies the power widths only when both are
given, and `--power-nets` alone is silently ignored.

Adjust `--gnd-via-distance` based on the board's highest signal speed, and
**floor every one of them at `3 x (via_size + clearance)`** — the tiers below
are electrical targets, the floor is what fits:
- Ultra-high (>1 GHz): the floor itself (2.25 mm at the default via+clearance);
  tighter is not buildable, so there is no tighter tier to offer
- High (100 MHz - 1 GHz): 3.0 mm
- Medium (10 - 100 MHz): 5.0 mm, which `/review-routed-board` grades coverage
  at; this tier gets no via step (Step 10 rule 10)
- Minimum physical limit: 3 x (via_size + clearance) -- 2.25 mm at the default
  0.5 via / 0.25 clearance, recomputed for whatever sizes the plan passes

### (No separate repair step — absorbed into Step 2, #562)
The old Step 5 (`repair_planes.py`) and its Step 5c reconnect
are **gone from the chain**: `route.py` finishes every run with the same
plane-repair engine (pad taps + region joins), the plane-copper cleanup,
and the KiCad-oracle exact-fill verify — and any oracle links its own
router can't route join the run's final reconciliation WITH rip authority,
so the old rip-then-reconnect two-step happens inside one invocation.
(Step 3 cannot rip — see its own note — so there is nothing to reconnect
after it.) `repair_planes.py` still exists
for repairing a board OUTSIDE this chain (e.g. a hand-edited board).

**Bound `repair_planes.py` by SCOPE** — a named `--nets` set, one net at a
time if you have to, and `--rip-blocker-nets` (an on/off switch, not a net
list) only with a small `--max-rip-nets` — and run it DETACHED. It takes no
wall-clock budget and no main does; see "THE SILENT-TIMEOUT FAMILY" under
*Verify, do not assume* for why, and for what to turn down instead, and for
the measurement that makes it concrete.
That measurement was taken HERE, on this tool, and it fired again on a
113-part board (run 15) — so do not assume a small board is safe.

**Check `protected_nets` is still there before relying on it.** `route_diff`
records the pair under `kicad_routing_tools.protected_nets` in the output
`.kicad_pro`, and any helper that *replaces* that project file rather than
merging into it silently deletes the record and re-exposes the pair. The tell is
the log line `N PROTECTED net(s) excluded from blocker rip-up` — but read it
only on a call that passed `--rip-blocker-nets`, because that is the only case
in which it prints at all. On such a call, a count that dropped or a line that
vanished means the protection is gone; on any other call its absence means
nothing. Otherwise read `kicad_routing_tools.protected_nets` out of the
`.kicad_pro` directly.

> **Never `cp` a board without its `.kicad_pro`.** A bare `cp a.kicad_pcb
> b.kicad_pcb` copies only the board and strands the sibling `.kicad_pro`, which
> holds the DRC floor (the Default-netclass clearance/track/via the chain routed to).
> The next routing step then reads no project, resolves its floor from the STOCK
> (looser) netclass, and its writeback stamps that looser floor over tighter copper —
> so KiCad grades correct sub-floor copper as phantom clearance violations (measured:
> a dropped 0.09 floor became 0.10 → 160 phantom grazes on one corpus board). Use
> **`python3 py_router/copy_board.py src.kicad_pcb dst.kicad_pcb`** — it copies the board plus every
> sibling (`.kicad_pro`, `.kicad_prl`, `.kicad_dru`, `.design-brief.json`) and self-records into
> the redo manifest — or, if you must use `cp`, copy the siblings too. The routing scripts also WARN when an input
> board has no sibling `.kicad_pro` (#441).
> A board that came without a `.kicad_dru` may have one after the first step: the rule `kicad_routing_tools copper off the edge`,
> by which KiCad holds tracks, vias and pours to the 0.2 mm a fab mills at, where the project asks for less at the
> board's edge or says nothing. The project's own `min_copper_edge_clearance` is left as the user has it (the pads are
> graded by it), so do not raise it, and do not take that rule for one of the user's.

### Step 6 of the example chain: Verify Results
The final board is `board_finished.kicad_pcb`, which the chain's last command
writes ("Finish the board" below) from the last routed board: `board_step2.kicad_pcb`,
or `board_step4b.kicad_pcb` when the optional Step 3 GND-via pass ran — the `route.py` that
CLOSES Step 3, never the `route_planes.py` output `board_step4` that precedes it.
Call that last routed board `board_final`: run the checks below on it before the
last command, since to route on you go back to it, and on `board_finished` after it.
Invoke `/review-routed-board board_final.kicad_pcb` for the full review (DRC,
connectivity, orphan stubs, length-match tolerances, GND return via coverage,
diff pair checks). If that skill is unavailable, run the raw checks — `check_drc.py`
**auto-grades at the `.kicad_pro` clearance the routing steps wrote** (the smallest
clearance any step used, including auto-stepped fine-pitch taps), NOT a hardcoded
0.25, so legitimately-tight fine-pitch escapes that are still fabbable don't read as
violations (#111/#226). A bare invocation is correct; pass `--clearance <floor>`
(from Step 4's `--design-rules` output) only to override:

```bash
python3 -X utf8 py_router/check_drc.py board_final.kicad_pcb 2>&1 | tee /tmp/step6_drc.txt
python3 -X utf8 py_router/check_connected.py board_final.kicad_pcb 2>&1 | tee /tmp/step6_connectivity.txt
python3 -X utf8 py_tools/check_orphan_stubs.py board_final.kicad_pcb 2>&1 | tee /tmp/step6_orphans.txt
```

**Coverage gate (mandatory — close the loop on Step 5b).** `check_connected.py`
already lists every net with ≥2 pads but no copper and no covering zone as
"Unrouted net with N pads" (it accounts for plane zones and ignores genuine
single-pad / no-connect nets). After Step 2's in-run plane finalize, **this unrouted list must
be empty** except for entries you can individually justify in writing (true
single-pad nets, deliberate no-connects). A fully-unrouted multi-pad net is a
coverage defect, NOT a shortfall to report-and-accept: it means a net fell
through the stage partition (Step 5b). For each one, go back and handle it —
route it, or add it to the plane step (a secondary ground gets its own pour
region per Step 5b) — then re-verify. Do not declare the board done while the
list has unjustified entries.

**Two reported reads on every routed board.** `check_complete.py` runs neither
of these, and only the first asks KiCad's own `connection_width` check, which sees
a web in a pour (`check_weird.py`'s `narrow-pad-joint` reads one track-to-pad case).
Run both and put their lines in the report. They are reported, not gating (#1334):
neither one changes a DONE, and neither sends the board back on its own.

```bash
python3 -X utf8 tests/stress/kicad_drc_compare.py board_final.kicad_pcb 2>&1 | tee /tmp/step6_kicad.txt
python3 -X utf8 py_tools/check_cycles.py board_final.kicad_pcb 2>&1 | tee /tmp/step6_cycles.txt
```

`kicad_drc_compare.py` took 2 s on a 21-part 2-layer board and 4 s on a 64-part
one; it refills the zones of a staged copy, never your board, so allow longer on
a large pour. Report from it:

- **`connwidth=N@<W mm`**: copper webs narrower than W, one `CONNWIDTH` row each
  (net, position), for instance a neck in a pour. W is the project's `min_connection`,
  else its `min_track_width`, staged for this run: KiCad's check is off by
  default, so a plain `kicad-cli pcb drc` of the same file can report none.
  `connwidth=not-graded` means no floor was recorded to grade at.
- **`thermal=` and `dangling=`**: pads short of spokes and dangling track ends
  at the project's severity (`STARVED-THERMAL`, `TRACK-DANGLING` rows).
- **Every `KICAD-ONLY` and `CHECKDRC-ONLY` row**, and any `NOT CLASSIFIED` line.

Its exit code covers only the `KICAD-ONLY` and `CHECKDRC-ONLY` rows:

| exit | means | do |
|---|---|---|
| 0 | compared, and the two engines agree on copper clearance. `connwidth=`, `thermal=` and `dangling=` can still be non-zero | read and report those three |
| 1 | a `KICAD-ONLY` or `CHECKDRC-ONLY` row | name each row. A `KICAD-ONLY` `shorting_items` may be a short `check_drc` missed: look at that copper before presenting the board |
| 2 | NOT RUN: no `kicad-cli`, or it failed on this board. It prints SKIP and `NOT RUN` and compares 0 boards | record NOT RUN, never agreement, and say so in the report. `py_tools/kicad_cli_path.py` says whether the tools can find it (#1418) |

Add `--baseline <the board the chain started from>` to subtract what that board
already carried, at the cost of a second KiCad run; a pile (parts staged off the
outline) cancels little (#1333).

`check_cycles.py` needs no KiCad and took 0.1 s on the same board. It lists
signal nets whose copper closes a loop or stacks overlapping same-net vias, and
exits 1 when there is one, 0 when not. Report each net with its `loops` and
`ovlVias`; `python3 -X utf8 py_tools/check_cycles.py board_final.kicad_pcb --net
<net> --verbose` shows the via coordinates of one net. Copper that
`check_weird.py` calls removable already fails `check_complete`, so a loop left on
a DONE board is one it did not call removable: tell the user rather than re-route
for it.

### Alternative: VCC as Wide Traces (No Plane)

If you prefer not to use a VCC plane, route VCC with wide traces instead:

```
### Step 1 (Alternative): Pour GND only
python3 -X utf8 py_router/route_planes.py board.kicad_pcb board_step1.kicad_pcb \
    --nets GND --plane-layers B.Cu

### Step 1b (Alternative): Fanout U9 Including VCC
python3 -X utf8 py_router/bga_fanout.py board_step1.kicad_pcb \
    --component U9 \
    --nets "*" "!GND" \
    --output board_step1b.kicad_pcb

### Step 2 (Alternative): Route ALL Nets, VCC as Wide Traces
python3 -X utf8 py_router/route.py board_step1b.kicad_pcb board_step2.kicad_pcb \
    --nets "*" \
    --power-nets GND VCC --power-nets-widths 0.3 0.5
```

VCC simply stays out of the pour assignments and rides the route step at
its wide power width; GND still pours in Step 1 and completes through the
route step's finalize like the main flow. If VCC wasn't fanned out, add
`--no-bga-zones U9` to allow router access.

## Step 7: Check for High-Speed Signal Requirements

### Length Matching (DDR, high-speed buses)

For DDR memory or other length-matched buses, detect signals that need matching:

```python
# What `--length-match-group auto` will form -- the engine's own classifier.
# Never substring-match: 'WE' is inside 'POWER', 'CK' inside 'JTAG_TCK' (#1247).
from length_matching import classify_ddr_nets
names = [n.name for n in pcb.nets.values() if n.name]
ddr = classify_ddr_nets(names)
ddr_groups = ddr['groups']           # {'byte_lane_0': [...], 'command_address': [...]}
# Two interfaces on one board name theirs: 'byte_lane_0 @ /LPDDR5/LPDDR5_A.'
left_out = ddr['lane_undeterminable'] + ddr['no_group_token']
```

The finishing command matches a DDR's lanes, and the nets of the board's own length and
skew rules, on the finished board, where it is known how long the longest net is and
what room is left. A group that is neither (another parallel bus the user wants matched), or
one the user wants closer than 1 mm on a board without rules, or matched in time, is
the route step's:
- `--length-match-group auto` for automatic DDR byte lane grouping. It
  groups only that step's `--nets`, so put the DDR nets the group needs in
  the same step. Any DDR net in `left_out` needs explicit patterns
- `--length-match-tolerance 0.1` for acceptable variance (mm)
- `--time-matching` if routes span different layers (accounts for dielectric)

### Impedance-Controlled Routing

For high-speed signals with impedance requirements:
- `--impedance 50` for 50Ω single-ended (calculates width per layer from stackup)
- `--impedance 100` with `route_diff.py` for 100Ω differential

### Bus Detection

A bus between a ball array and another ball array, or a fine-pitch row part,
can be routed whole by the topo bus step (Step 1a, `awx/route_bus.py`,
experimental), where the user asks for it. `route.py` has no bus mode: it routes
parallel nets one by one.

## Step 8: Handle Special Cases

### 2-Layer Board with Dense Components

On 2-layer boards, BGA/PGA fanout may fail for some inner pins due to
insufficient routing channels. Options:
- Accept partial fanout; router will complete remaining connections
- Skip fanout entirely; direct routing often works for through-hole PGA

**Dense 2-layer boards: treat B.Cu as a real routing layer, not a plane.**
Reserving B.Cu for a GND plane (and/or pricing it 3×) turns a congested
2-layer board into single-layer routing — a dense 2-layer corpus board's human
original carries 47% of its routed length on B.Cu and pours GND *around* the
routes on both sides afterwards; a plane-first chain on the same board left 25
nets open. On a dense 2-layer board: route signals on BOTH layers at cost 1.0
(long-haul nets cross on the back), then pour GND last (`route_planes.py`
after the signal steps — the pour flows around existing copper; 80% of human
2-layer boards pour BOTH sides this way), and close the chain with one more
`route.py --nets "*"` at the signal steps' parameters: a late pour connects
nothing until that step's in-run finalize welds it (see "End every chain on
route.py"; never `repair_planes.py`, which repairs at the board's class via
and track, not the chain's sizes). The signal steps may leave GND out
(`--nets "*" "!GND"`) or keep it; either way that closing step is the one
that claims GND (Step 5b, R14). Power rails as pours are a minority
practice on 2-layer (≈38% of human boards) — pour them too when there's room,
but GND-both-sides is the priority. Only plane-first on 2-layer boards with
light signal content. (The autorouter pours GND on B.Cu first on every 2-layer board
and routes at `--layer-costs 1.0 1.5`: another arm to compare with.)

**Important:** If you skip fanout for a BGA/PGA component but still need to connect its
internal pads, use `--no-bga-zones <component>` to disable the automatic exclusion zone
and allow the router to enter the dense pin area:

```bash
python3 py_router/route.py board.kicad_pcb \
    --nets "*" \
    --no-bga-zones U9 \
    --output board_routed.kicad_pcb
```

Without this flag, the router auto-detects BGA/PGA zones and avoids them, which would
leave internal pads unconnected if they weren't fanned out.

### 2-Layer Through-Hole Bus Boards (DIP logic, vintage CPU/MPU boards)

Recognize it in Step 1: two copper layers, nearly every pad through-hole, and
multi-drop address/data buses -- nets of 8-14 pads strung across rows of DIP
RAMs, ROMs and peripherals. Home computers, pinball and arcade MPUs, and modern
retro SBCs are this class. The corpus-measured defaults are the wrong prior
here: route the signal step with

```bash
--layer-costs 1.0 1.0 --direction-preference-cost 4000 --turn-cost 2000 --via-cost 150
```

and run the defaults as a second arm only if you want the comparison. Measured
on three corpus boards of the class (c64_250407, fellapc_6502,
duodyne_z80_proc), routing every signal net with the hand-laid power copper
held fixed:

| board (signal nets) | arm | open | real DRC | vias | segments | on layer axis | diagonal |
|---|---|---|---|---|---|---|---|
| C64 motherboard (201) | defaults | 3 | 6 | 2496 | 13963 | 47% | 41% |
| | the four flags above | 0 | 0 | 1144 | 5212 | 88% | 12% |
| | hand layout | - | - | 432 | 5468 | - | - |
| 6502 PC (203) | defaults | 0 | 0 | 1170 | 6638 | 36% | 41% |
| | the four flags above | 0 | 0 | 831 | 4323 | 79% | 18% |
| | hand layout | - | - | 470 | 3184 | - | - |
| Z80 backplane CPU (241) | defaults | 11 | 0 | 2565 | 13706 | 42% | 43% |
| | the four flags above | 0 | 0 | 1473 | 7543 | 83% | 16% |
| | hand layout | - | - | 212 | 5556 | - | - |

Directional on all three: completion better on two and equal on one, vias
-29% to -54%, segments -35% to -63%, never worse. "On layer axis" is the
share of track running F.Cu horizontal / B.Cu vertical.

What each flag does (the C64's 24-net A/D bus subset, every arm 24/24
connected):

- **`--layer-costs 1.0 1.0`** is necessary but does not organize. The 2-layer
  pricing of B.Cu at 3x makes a vertical run cheaper on F.Cu than on B.Cu, so
  everything piles onto the top at any angle. Equal costs alone cut vias
  497 -> 396 but left 40% diagonal and MORE segments (3585 vs 2535).
- **`--direction-preference-cost`** is the organizing lever: 2000 put 69-74%
  of track on the layer's axis, 4000 put 88-89%. The axes are fixed -- F.Cu
  horizontal, B.Cu vertical, alternating down the stack -- and no flag swaps
  them. fellapc's hand layout runs the opposite convention and the flags
  still cut its vias 29%.
- **`--turn-cost 2000`** keeps a strong preference from jogging: preference
  4000 on equal layer costs alone used 2626 segments, and 1268 once turn cost
  2000 and via cost 150 were added (those two were not measured apart).
- **`--via-cost 150`** cut vias by about a quarter (356 -> 273, at
  preference 2000 and turn cost 2000) with completion unchanged; 300 bought
  about 8% more for longer track.

**Two of the four flags reach only the nets the run's plan leaves to the search.**
`route.py` plans its nets together before it lays one, and that plan reads
`--layer-costs` and `--via-cost`; it knows no lane axis and no price of a turn. The
table above was measured net by net. On the repository's `interf_u_unrouted` (2
layers; every net but GND and VCC, 108 of them and all planned, at 0.2 mm track and
clearance) the copper is the same to the last track with and without `--direction-preference-cost 4000 --turn-cost 2000`; planned at
`--layer-costs 1.0 1.0 --via-cost 150` it has 21 vias, net by net with all four flags
85. Where the lanes matter more than the vias, route a second arm with
`KICAD_PLAN_TOGETHER=0` before the command: there all four act.

This contradicts nothing measured: Step 2c's "much higher starves dense
boards" and the leave-at-default advice below are findings on the dense,
mostly-SMD corpus. On this class 2000-4000 starved nothing, and the defaults
were the arm that left nets open.

Set the expectation before routing: **H/V discipline is tidiness, not a via
count a human would reach.** The router routes a multi-drop net as separate
pin-to-pin links, each paying its own layer change at a corner, where a human
runs a chip column on one layer or flows 45-degree bundles across the board.
The Z80 board's hand layout does the latter and needs 212 vias; the flags'
1473 is still 43% under the defaults' 2565. No parameter closes that gap.

A board this size (the C64 is 390x180 mm) peaks around 5 GB per `route.py`
run at the default grid, so run comparison arms one after another on a small
machine.

**A 2-layer through-hole board WITHOUT the buses** (a light interface or
analog board) is not this class, and the table above does not cover it.
One board is on record: GND poured on B.Cu, nearly every pad through-hole,
the defaults of then (`--layer-costs 1.0 3.0`, via cost 75) routed every net with 16
vias and 539 mm of copper, and `--layer-costs 1.0 1.0 --via-cost 600`
routed every net with 0 vias and 535 mm. The likely reason: every link
starts and ends on a pad present on both layers, so with B.Cu not priced 3x
it can run wholly on either layer, and a high via cost keeps it there. One
board is not a default, so route both as arms and keep
the better (blocking first, then vias, then copper).

### Multi-Layer Boards (4+ layers)

**Precedence: the Step 5a-tuned DENSITY GATE outranks this section.** The
survey below describes HUMAN practice, and our engine measurably matches it
only on DENSE boards. On STANDARD boards (the tier as Step 5a-tuned defines
it — do not re-derive it here) the measured-optimal map is Step 5a-tuned's:
inner-only pours, the dominant rail poured, rails past six as wide traces (see
the Step 5a-tuned A/B: four small boards, floods → 16 opens
total; inner-only → 0). Read this section as the Tier-DENSE playbook and
as background on why pours matter at all.

**Pour philosophy (from a survey of the human-routed corpus): pour EVERY GND
and power net that has more than a few pads, and treat pours as cheap.** Human
boards deliver power as copper pours, not tracks — a rail's ball/pad drops a
via straight into a pour instead of consuming a routed track through the
congested escape field. A dense 6-layer BGA board in the corpus that a
plane-light plan (GND-only, rails as wide tracks) left ~26% incomplete spends
~20% of its track copper on rails the human never routes at all. Concretely:

- **Which nets:** GND always, plus every power rail with more than a few pads
  — and pouring scales with layer count. Across ~400 human corpus boards,
  86% of 4-layer, 97% of 6-layer, and 100% of 8-layer boards pour power rails
  (2-layer boards: 38% — GND-only flood is the 2-layer norm). Humans pour
  even small rails (corpus median poured net ≈ 3 pads); a board with many
  rails gets many pours — human 4-layer boards commonly pour 5–15 distinct
  nets, dense 6-layer boards 10–20.
- **Which layers — any, including routing layers.** Pours are not confined to
  dedicated plane layers: 80–100% of human boards at every layer count pour
  copper ON their outer routing layers, flooding GND/rails around the
  finished tracks. The layer typology that recurs:
  - **4-layer:** signals+pours on F/B; one inner = solid GND; the second
    inner is a minority-solid choice (corpus: ~23% solid power, the rest
    SPLIT multi-rail (`/recommend-plane-mappings` Step 3b), route+pour, or
    plain routing when the board is dense and signals need to cross inner).
  - **6/8-layer:** solid GND planes nearest the outer signal layers (In1 and
    the last inner — 2/3 of human 6/8-layer boards have a solid plane
    adjacent to an outer layer), split power planes and/or route+pour in the
    middle, signals concentrated on F/B plus one inner "highway" layer.
- **High-speed nets need an UNSPLIT reference plane on the adjacent layer.**
  Whatever else moves, keep one solid (not split, not track-fragmented) GND
  plane directly under each layer that carries high-speed routes (DDR/RAM
  buses, USB HS, SerDes, RF — from `/find-high-speed-nets`). Split planes and
  route+pour layers are fine anywhere that isn't a high-speed reference.
- **Dense boards (BGA ≥ ~100 balls, DDR/SDRAM buses): keep escape-depth layers
  ROUTABLE, but still poured.** Don't let plane assignments turn the region
  around a big BGA into 2-layer routing — long-haul nets need to cross
  *through* inner layers (1–2 vias each). The resolution is order, not
  abstinence: solid planes pour FIRST (Step 1, the pour); a layer signals must cross
  keeps its cost low (≤1.5) and gets its rail pours LATE (after the signal
  steps, like the 2-layer flow below — the pour flows around existing copper).
  Never leave a many-pad rail as pure tracks because its natural layer is
  shared with routing.
- **Check where the BGA fanout escapes landed before finalizing the plane
  layers** — a plane on a layer full of escape stubs leaves the route step
  threading its plane taps through a crowded field. Pick solid-plane layers
  the escapes avoid.

**Adapt the pour plan to the BOARD TYPE (measured across ~400 human corpus
boards, grouped by dominant component/function):**

| board type | human pour strategy |
|---|---|
| **Fine-pitch big BGA** (≥100 balls, ≤0.5 mm) | The most pour-heavy class: median poured nets 5 (4L) → 17 (6L) → 21 (8L). But median only ONE solid plane per board — a third have NONE. Keep nearly every layer routable (split + route+pour), pour many rails around the routes, and deliver every rail near the BGA by pour+via, never by tracks through the escape field. |
| **Big BGA, coarser pitch** (≥100 balls, >0.5 mm) | Same direction, milder: rails poured on 84% of boards, median ~6 nets; solid GND + split power inners are common. |
| **RF / radio** | GND-dominated: typically ONE GND net poured as many islands on every layer (coplanar grounding around RF traces); few rail pours. Keep GND pours tight to the RF path; rails as tracks are fine. |
| **Power / motor** | Heavy-current rails (V+, GNDPWR, phase outputs) are ALWAYS pours — 40–90-pad rails delivered as multi-layer copper regions, never wide tracks. Pour every supply rail on every layer it visits. |
| **Keyboard / LED matrix** | Humans pour nearly every net (rows, columns, LED chains) as small local zones on both sides of a 2-layer board. Our chain approximates this with: route both sides thin, then GND+rail pours; don't fight for a dedicated plane side. |
| **MCU / QFN, light 2-layer** | Modest: GND flood both sides (80%), rails poured on ~40–60%; a couple of pours is normal, don't force more. |

**MANDATORY whenever any layer carries a solid plane: derive `--layer-costs`
from the plane plan and pass it to EVERY signal-routing step** (`route.py`,
the finalize's reconciliation, retries, **and `bga_fanout.py`** — it takes the
same vector, and a negative entry there FORBIDS escape copper on that layer,
which is exactly Step 10 rule 3). A measured failure mode: a 6-layer BGA
chain poured three solid inner planes and then passed NO `--layer-costs`
anywhere — signals crossed all three pours at cost 1.0, shredded them into
islands, and the board graded worse than a plane-light plan. Pour-first order
means the plane layers are already known when the signal steps run; there is
no excuse to omit this. (`route.py` now prices a layer that carries a plane
when the step runs, 3.0 or 2.5; `bga_fanout.py` and `route_diff.py` still take
every layer at 1.0.)

**Derive `--layer-costs` from the plane plan — penalize the plane-reserved
layers (issue #185).** Without it no step knows which inner layers are about to
become planes, and the first pass may cross those that are. Once you've decided the plane→layer map (via
`/recommend-plane-mappings` or the `route_planes` call you're about to make),
pass `--layer-costs` to the **signal** `route.py` step (and the later reconnect
passes) that keeps signals off each ground plane -- forbidden on the first pass,
expensive on the later ones (Step 2, #1522) -- and prices a layer of supplies
alone at 2.5, so signals take the signal layers first:
```bash
# GND plane on In1.Cu, power plane on In2.Cu:
py_router/route.py ... --layers F.Cu In1.Cu In2.Cu B.Cu --layer-costs 1.0 -1 2.5 1.0   # first pass (fanouts and pairs: 1.0 -1 -1 1.0)
py_router/route.py ... --layers F.Cu In1.Cu In2.Cu B.Cu --layer-costs 1.0 3.0 2.5 1.0  # a later pass, for the nets left open
```
- **~3× is #185's sweet spot on boards where F/B alone can carry the signals**,
  and the price the Step 2 chain's later passes cross a solid inner plane at
  (its first pass forbids it). Step 5a-tuned and Step 2c
  measured **6.0** for the recipes THEY select; both live in this file on
  purpose, scoped to their own cases. #185's figures are why the floor is
  not 1.0:
  any value ≥2× keeps signals off the planes and doesn't hurt completion; ≥5×
  just adds vias/copper for negligible further gain. Order matches `--layers`;
  keep the real signal layers (F.Cu/B.Cu) at 1.0. **On dense boards (BGA ≥
  ~100 balls / DDR buses) where an inner layer was deliberately left
  signal-routable (see the dense-board exception above), keep that layer at
  1.0–1.5** — 3× on the only spare layer starves the long-haul nets that need
  it (measured: a 4-layer FPGA corpus board failed 72 nets at 3×; its retry at
  1.5 was the correct call).
- **Why it matters — it's a cascade, not just tidiness.** Signals crossing a
  plane layer fragment the pour into islands; the route step's plane finalize then
  carpets the layer with island-stitching tracks. Keep signals off the plane
  layers and the planes stay whole, so the repair has almost nothing to stitch.
- **Measured on a 4-layer corpus board** (In1=GND, In2=+3.3V/+3.3VA), full chain,
  default `1.0 1.0 1.0 1.0` vs smart `1.0 3.0 3.0 1.0`, both fully connected and
  DRC-clean:

  | | default | smart 3× |
  |---|---|---|
  | total segments | 4857 | **2966 (−39%)** |
  | signal copper on plane layers | 307 mm | **44 mm (−86%)** |
  | vias | 309 | 318 (+9) |

  The 39% segment drop is the carpet disappearing because the planes stayed whole.

This is the 4-layer analogue of the 2-layer rebalance in best-practice #8 / #178:
in both cases derive the costs from how the layers will actually be used, rather
than taking the blunt default.

### Differential Pairs Present

Insert diff pair routing after fanout but before single-ended signals:

```bash
python3 py_router/route_diff.py board.kicad_pcb \
    --nets "*LVDS*" "*USB*" \
    --diff-pair-gap 0.15 \
    --layers F.Cu In1.Cu In2.Cu B.Cu \
    --output board_diff.kicad_pcb
```

**Escape layers (multi-layer boards):** like `bga_fanout.py`, `route_diff.py`
defaults to `--layers F.Cu B.Cu` only. On a 4+ layer board you MUST pass every
copper layer — when a pair was escaped by `bga_fanout.py` onto an INNER layer,
`route_diff.py` can only launch from those escaped stubs if that inner layer is
in `--layers`. Omitting it strands the inner-layer stubs and silently drops
those pairs (you'll see a low routed-pair count, e.g. 8/40 instead of 22/40 —
issue #116). Use the same copper-layer list you passed to `bga_fanout.py`; drop
`--layers` only for true 2-layer boards.

Key options:
- `--diff-pair-gap 0.1` - Gap between P and N traces (mm)
- `--no-gnd-vias` - Disable automatic GND via placement near signal vias
- `--diff-pair-intra-match` - Match P/N lengths within each pair, in this step already. The
  finishing command does it later and better for every fast pair ("Both lines of a fast pair
  equally long", above); give it in a chain that ends without that command. Its verdict
  (`intra_pair_matching[].status`) is read off the shipped copper (#1303), so a
  `matched` means the board's P/N skew is inside its tolerance. The tolerance
  is a `.kicad_dru` `(constraint skew (max ..) (within_diff_pairs))` rule's
  max where one binds the pair -- and such a rule turns matching on for its
  pairs without the flag -- else 0.1 mm; an explicit `--length-match-tolerance`
  overrides both. The step records each matched pair and its tolerance on the
  board, and check_drc and board_score grade the pair at it where no rule
  binds it (#1503). Where the pair has a hard skew budget, declare it as such
  a rule: KiCad grades it too. A board whose project declares a
  diff-pair net class (a `diff_pair_gap`/`diff_pair_width` that differs from
  Default's) needs such a rule: board_score only MEASURES a pair nothing
  grades, and `check_complete` names the declaration in its reason
  (DISCLOSED, not counted) until a rule binds it, e.g.
  `(rule "pair skew" (condition "A.NetClass == '100ohm'") (constraint skew
  (max 0.15mm) (within_diff_pairs)))` in `<board>.kicad_dru`. A rule whose
  condition names a class or net the board lacks grades nothing, and check_drc
  says `NOT GRADING`
- `--swappable-nets "*rx*"` - Allow target swap optimization for memory lanes

### QFN/QFP Components (Perimeter Pads)

Use `qfn_fanout.py` instead of `bga_fanout.py`, once Step 3's benefit check
says the part gains from a fanout at all (a perimeter-only part is a
candidate to compare, rule 3):

```bash
python3 py_router/qfn_fanout.py board.kicad_pcb \
    --component U1 \
    --nets "*" "!GND" "!VCC" \
    --output board_qfn.kicad_pcb
```

Exclude the plane nets exactly as Step 1b does for a BGA (`"*" "!GND" "!VCC"`,
naming the board's own plane nets): a stub on a poured net is copper the pour
connects anyway, and it ships as a dangling tail once the pour welds the pad
(#1332).

**On a board with inner copper layers the default lays the part's lattice, not
stubs** (the log's `QFN_FANOUT_PATH U1: lattice`, `fanout_paths` in `JSON_SUMMARY`).
It plans the way of every pin together, on any layer, reads the sizes, `--clearance`
and `--grid-step`, and does not read `--nets`, `--power-nets` or `--layer` (the run
says which it was given); a differential pair's legs it leaves as two short stubs side
by side for `route_diff.py`. What the rest of this section says of stubs, `--width`
and `--power-nets` holds for the stub fanout: a 2-layer board, `--method stubs`,
`--escape-method underpad` or `--allow-via-in-pad`, and what the lattice leaves to it.

**Pass the route step's own `--power-nets ... --power-nets-widths ...` to
`qfn_fanout.py` too.** route.py keeps the copper a fanout laid, so a power
pin's stub drawn at `--width` ships at it (#1318: steppenprobe's +1V8 and +3V3
stubs were 7.6 / 6.9 mm of copper under the 0.3 mm rail). With them, a power
net's stub on a pad at least as wide as the rail is laid at the rail's width
wherever it fits and at `--width` where it does not; a rail wider than the pad
leaves its stubs at `--width`.

The stub fanout creates a stub for each pad, every piece at 0, 45 or 90 degrees: the
pins about the middle of a row go straight out, the ones toward its ends turn 45
degrees outward, the nearer the end the earlier. A stub that
reaches a same-net pad on its way out (a pin's own decoupling cap beside it)
ends on that pad rather than running past it (#1332); the run prints
`Same-net pads: N stub(s) end on a same-net pad they reach`. On a crowded
fine-pitch edge where the surface fan has no room, add `--escape-method underpad`
(drop a through-via past each pad) and, if a boxed-in leg still drops,
`--allow-via-in-pad` so the via can sit on its own pad and stagger inward — see
"Crowded fine-pitch QFN edge" above.

**Clearance (#1328, #1529).** Omitted, `--clearance` is the board's Default
net-class clearance, as on `route.py`, and the other net classes are honoured
pairwise and kept; in a chain pass `--clearance-ceiling <floor>` and it caps
the run clearance and every class that asks no more than the board's ordinary nets at
`min(class, floor)`, exactly as the route step's ceiling does. A pad whose
straight escape cannot clear at it is retried at lower clearances (under the
default `--escalation fab`; `off` drops it instead) and keeps the first that
clears: the run prints `Clearance escalation (#1328): N stub(s) ...`, the
`JSON_SUMMARY` lists them in `escalated` and as `clearance` rows (site
`qfn escape`) in `design_rules`, and the project floor written back is the
lowest rung actually used. So a short `failed` list is rarely a reason to pass a
lower `--clearance` by hand; read `escalated` first.

Like `bga_fanout.py`, `qfn_fanout.py` ends with a `JSON_SUMMARY` carrying
`drc_grazes` (graded at the floor it writes back). **Parse it after the fanout:** if
`drc_grazes.segment_segment > 0` the escape stubs of two adjacent tight-pitch
pads (often a diff pair) graze each other: the pitch leaves no room for the
width and the clearance — re-run with a thinner `--width` toward the fab floor
until it's 0 (issue #179; see the `drc_grazes` bullet under Step 1). All pads
keep escaping (`failed` stays 0).

**Pins on the routing grid: a fine-pitch QFN goes onto the grid, the board
does not go down to it.** A four-sided part at <=0.5 mm pitch used to put
every step of the chain on `--grid-step 0.05`. Make the choices
`autoroute.py` makes (`autoroute.lattice_plan`):

1. **Are its pins on the 0.1 mm grid?** Only each pin's position ALONG its
   row matters: a stub runs out from its pin and stops on any grid line. A
   0.4 or 0.5 mm pitch puts a whole row one move off the grid. When the part
   is unlocked and no copper ends on its pads yet, nudge it there first,
   before the planes step:
   `python3 py_placer/place_pose.py IN.kicad_pcb OUT.kicad_pcb set U3 X Y --allow-routed`
   (at most 0.05 mm on each axis; refused there for a neighbour, the line on the
   other side). Stay on 0.05 for the whole chain when it is a grid array
   (`bga_fanout.py`), when its pitch is not whole 0.1 mm steps, or when a part
   off the grid has to stay where it is (the user's `--keep-placement`, a locked
   part, copper on its pads).
2. **Fan it out with `--grid-step 0.1`.** Two stubs never run closer than their
   pins stand, so a pitch that takes the straight escapes takes the whole
   fan-out, and each stub ends on the grid.
3. **Read `JSON_SUMMARY.off_grid_ends`.** Empty: every later step (diff
   pairs, route) runs at `--grid-step 0.1`. Any entry: those steps at 0.05.

The grid is whole-board, so halving it quadruples its cells: on a large board
the 0.05 mm chain is the one that runs out of memory.

**Tight pins and ball arrays go onto the grid too, each part by itself.** The way
between two neighbouring escape vias of a ball array runs along its rows and columns,
and the grid passes it only where a line of the grid lies inside its few hundredths of
a millimetre of spare: an array a hair off the grid closes its whole field to every
step. The same goes for a pin between two others where the user's own rules leave a
track nothing to spare: 0.2 mm wide at 0.2 mm clearance out of 0.2 mm pins at 0.4 mm
pitch, it fits on the pin's middle alone. `autoroute.py` works out every such shift;
ask it, **with the flags the user's wishes stand for** (`--board-rules` where the
board's own rules are kept, `--keep-placement` where no part may move, and
`--bus-step` where the plan has one), and make them all in one call before the planes
step. The parts beneath a shifted array go along with it ("moves" lists them too, and
"along" says with which one): the designer set them between its vias. Where the call is
refused because a part would touch a small one beside it (its `JSON_SUMMARY` names the
two), give that one the same shift and ask again:

```bash
python3 -X utf8 py_router/autoroute.py board.kicad_pcb /tmp/dry.kicad_pcb --dry-run [--board-rules] [--keep-placement] [--bus-step]     # AUTOROUTE_ANALYSIS "moves": {"U3": [dx, dy, x, y, rot], ..}; "grid": the grid step of the whole chain; "later_grid", where it says one: that of every route pass but the first; "first_grid", likewise: that of the first route pass
python3 -X utf8 py_placer/place_pose.py board.kicad_pcb board_on_grid.kicad_pcb set U3 <x+dx> <y+dy> set U7 <x+dx> <y+dy> --allow-routed
```

**Tracks that lie closer on the fine grid.** 0.25 mm wide at 0.2 mm clearance is a track
every 0.45 mm on the 0.05 mm grid and every 0.5 mm on the other. The first route pass, with
every net to route, still takes `--grid-step 0.1`, in a fraction of the time; the passes
after it take `--grid-step 0.05` (`later_grid` above).

**More than 300 nets on the fine grid.** One part whose pitch is no whole number of 0.1 mm
steps puts the whole chain on `--grid-step 0.05`. On a board of more than 300 nets the first
route pass takes `--grid-step 0.1` all the same (`first_grid` above): its plan of all the nets
takes a third of the time there, and what it leaves open has the fine grid in the next pass.
Not with a ball array of more than 16 balls closer than 0.8 mm: the coarse grid has no line
between them.

### Power Net Width Options

Instead of routing power separately, use `--power-nets` with signal routing:

```bash
python3 py_router/route.py board.kicad_pcb \
    --nets "*" \
    --power-nets "GND" "VCC" "+3.3V" \
    --power-nets-widths 0.5 0.4 0.4 \
    --output board_routed.kicad_pcb
```

First matching pattern determines width. Useful when not using planes.

**Size power widths for the destination pitch, not just the current.** A
0.3–0.5 mm trunk physically cannot reach interior balls of a ≤0.8 mm-pitch
BGA (at 0.5 mm pitch only one ~0.09 mm track fits between balls; at 0.8 mm a
0.25 mm trace + 0.09 clearance is a knife-edge). The power step's automatic
tap neck-down helps at the pad, but if a rail feeds MANY interior balls
(core rails like +1V1/P1.35V/VCC_1V8), a fat-track tree through the ball
field fails outright — the human originals feed such rails with zones on
every layer plus 0.09–0.2 mm necks. For those rails prefer a plane/region
(`/recommend-plane-mappings`), or set the rail's width to what the ball
field admits (e.g. 0.15–0.2) rather than the open-field ideal.

The neck-down zone (`--neckdown-length`, 2.5 mm from each pad) is laid at the
rail's width capped at the pad's short side wherever that fits, and at
`--track-width` only where it does not (#1318): a 0.3 mm rail into a 0.3 mm
LQFP pin keeps 0.3 where the neighbours allow. What still ships narrow is in
the JSON summary's `power_widths` (and one `power copper shipped under width`
row per net in `design_rules`), and the step's last lines name each place longer
than a pad's neck, the worst first: `+12V 36.2 mm down to 0.25 of 3 mm at J7.5`
(`power_widths.<net>.narrow_places`).

### Target Swap Optimization (Memory Routing)

For swappable signals (e.g., memory data lanes where any DQ can connect to any):

```bash
python3 py_router/route.py board.kicad_pcb \
    --nets "*DQ*" \
    --swappable-nets "*DQ*" \
    --output board_routed.kicad_pcb
```

Uses Hungarian algorithm to find optimal assignments minimizing crossings.

### Schematic Synchronization After Swaps

When routing performs polarity swaps (P↔N) or target swaps, the schematic can get
out of sync with the PCB. Use `--schematic-dir` to automatically update:

```bash
python3 py_router/route_diff.py board.kicad_pcb \
    --nets "*LVDS*" \
    --swappable-nets "*LVDS*" \
    --schematic-dir /path/to/kicad/project \
    --output board_routed.kicad_pcb
```

This updates the `.kicad_sch` files with any pad swaps made during routing.

**Shared symbols are refused, not rewritten (#489 §3).** Pin numbers live in the
file's `lib_symbols` definition, which every instance of that `lib_id` shares. When
a second component uses the same symbol — the common case for connectors, identical
channels, and multi-channel analog — the swap is **refused** for that file with a
message naming the sharers, because applying it would silently re-pin those other
components too. The units of one multi-unit part (U2A/U2B) share the definition
legitimately and are still updated. A refused swap means board and schematic
disagree on those pins: report it and tell the user to fix it by hand (or give the
component its own uniquely-named symbol) before fabricating.

**Important:** After routing with swaps, ask the user:
> "The router performed X polarity swaps and Y target swaps. Would you like to
> update the schematic to match? If so, provide the path to your KiCad project
> directory and I'll re-run with `--schematic-dir`."

Schematic sync is **disabled by default** to avoid unexpected changes. Only enable
when the user confirms they want schematic updates.

### Guide Corridors (user-drawn preferred routes)

When specific nets keep taking bad paths (or the user wants control over where a bundle
runs), the user can draw a polyline on `User.1` in KiCad and re-route those nets with:

```bash
python3 py_router/route.py board.kicad_pcb --nets "SPI*" --guide-corridor --output board_routed.kicad_pcb
```

The route follows the line as waypoints, strictly best-effort — a guide never makes a route
fail or adds vias. See `docs/configuration.md` "Guide Corridor Options" for details.

**Scope rule: do NOT draw guide corridor geometry yourself.** Suggest *in words* where a
corridor would help ("a line on User.1 south of J3, between the mounting hole and C14") and
let the user draw it; then incorporate `--guide-corridor` into the plan.

### Keepout Zones

**An antenna needs none drawn.** Its area is on record (Step 4.5 of `/find-high-speed-nets`), and every step
keeps its copper out of it; where the datasheet's clear area is larger than the part, that is the row's
`area`. A keep-out is for ground that no record tells: a sensitive analog front end, the user's own reasons (a
metal clip, a window in the case). Recommend closed polygon(s) on `User.2` there, and add `--keepout` to every routing step (`route.py`,
`route_diff.py`) so tracks and vias stay out on all copper layers. Same scope rule as guide corridors:
describe where the keepout should go; the user draws it.

### MPS Layer Swap (crossing conflicts)

When MPS ordering reports crossing conflicts (nets in Round 2+), or failures show pairs of
nets repeatedly ripping each other up, add `--mps-layer-swap` to attempt layer swaps that
eliminate same-layer crossings before routing begins.

### Vertical Track Alignment

Leave it off: `--vertical-attraction-cost` stays at its default 0, on any
layer count. The #584 campaign kept it at 0 deliberately, because turning it on
cost 2.3× CPU for worse routing. It is also net-agnostic: it pulls a track
toward ANY other net's copper on another layer, not toward its own net.

### Plane Via Placement Options (route_planes.py)

- Multiple nets can share one plane layer (split round spines routed on it): `--nets GND VCC --plane-layers In2.Cu In2.Cu`
- `--same-net-pad-clearance <mm>` (> 0) keeps every via the step places (stitching, thermal arrays, GND return vias) off same-net pads and their paste openings at that edge-to-edge clearance (an exposed pad's thermal array is exempt from its own pad, never from its paste, #2063), and records it in the `.kicad_pro` so later steps inherit it (#581); default: the project's recorded value, else via-in-pad allowed
- The pour places NO tap vias and draws NO traces (#562), so it has no via-search or blocker-rip knobs: `--max-search-radius`, `--max-via-reuse-radius`, `--close-via-radius`, `--rip-blocker-nets`, `--max-rip-nets` and `--reroute-ripped-nets` are REMOVED. Do not emit them. Plane pads are welded by the route step's pour-launch and its in-run plane finalize.

### Net Ordering Strategies

The order is that of the nets the run's joint plan leaves to the search: a planned net
is laid at once, whatever its turn (`--net-priority GLOB:N` is what the plan reads: a
higher N keeps its ground).

| Strategy | Flag | Best For |
|----------|------|----------|
| MPS (default) | `--ordering mps` | General routing, minimizes crossings |
| Inside-Out | `--ordering inside_out` | BGA escape routing |
| Original | `--ordering original` | Manual control |

### Useful Utility Scripts

| Script | Purpose |
|--------|---------|
| `list_nets.py board.kicad_pcb --component U1` | List all nets connected to a component |
| `list_nets.py board.kicad_pcb --component U1 --pads` | Show pad-to-net assignments |
| `check_orphan_stubs.py` | Find traces ending without connection |

### Debug and Visualization Options

When routing fails or behaves unexpectedly:

```bash
# Verbose output with diagnostic info
python3 py_router/route.py board.kicad_pcb --nets "*" --verbose --output board_debug.kicad_pcb

# Debug geometry on User layers (visible in KiCad)
python3 py_router/route.py board.kicad_pcb --nets "*" --debug-lines --output board_debug.kicad_pcb


# A* search statistics
python3 py_router/route.py board.kicad_pcb --nets "*" --stats --output board_debug.kicad_pcb
```

### Post-Routing Enhancements

**`--add-teardrops` exists and this skill does not plan it.** Only 7% of human
boards use teardrops, so it is not a default worth spending; the plan leaves
the tool's connection style alone (as it does `--thermal-relief`). No command
is given here on purpose — a copy-pasteable one is what made this section read
as a recommendation, and `route_plan_check` R07 refuses a plan carrying it.

### Advanced Routing Parameters

For difficult boards, consider tuning these parameters — every row below is one
you may set. **`--max-iterations` is NOT among them** (`--max-iterations`,
default: 200000, `routing_defaults.MAX_ITERATIONS`): the A* base budget
self-extends to 1e7 while the search is still progressing (#529, default on).
Below the base you can only make the router give up sooner than it would have;
above it you are asking for less than #529 already grants. Either way the
number does nothing a plan wants. Do not put it in a plan; `route_plan_check`
R09 refuses one that carries it. It used to be a row in this table, under a
heading inviting the reader to tune it. (The repo's own long-running
integration tests do pass larger values — that is a test harness pinning a
bound, not a plan.)

| Parameter | Default | Effect |
|-----------|---------|--------|
| `--max-ripup 3` | 3 | Max blocking nets to rip up and retry |
| `--no-smoothing` | (smoothing is ON) | Disables #536 octolinear smoothing. A/B only — OFF measured ~20 nets worse across 147 boards |
| `--heuristic-weight 2.3` | 2.3 | >1 = faster but may miss tight routes, 1.0 = optimal. 2.3 = the corpus dose-response peak (#586: 1.7 and 3.0 both worse; do not "tune it down for quality" -- measured, not intuitive) |
| `--via-cost 120` | 120 | Higher = fewer vias, longer paths. 120 = 12 mm of track for a via, measured over 650 whole boards (#2283) |
| `--grid-step 0.1` | 0.1 | Smaller = finer routing but slower and more memory; a fine-pitch QFN goes onto the grid rather than the board down to 0.05 (QFN/QFP Components, "Pins on the routing grid") |

Leave these at their defaults: `--direction-preference-cost` (default: 250)
and `--turn-cost` (default: 1000) were measured on the corpus and no other
value held up; `--proximity-heuristic-factor` (default: 0.02) beat 0, 0.01
and 0.04 on a five-board probe and has had no corpus A/B since. Exception:
2-layer through-hole bus boards, where Step 8 raises the first two together
with `--layer-costs` and `--via-cost` (Step 8 also has a one-board arm for
through-hole boards without the buses).

**Via-in-pad is allowed by default (#1025).** `route.py` may put a via in a
same-net SMD pad (an escape via, a via-in-pad rescue, a plane tap) and then
prints `FAB NOTE: N via(s) placed in pad(s)`; such a via must be filled and
capped (IPC-4761 Type VII), which the fab charges for. To keep every via off
same-net pads and their paste openings, pass `--same-net-pad-clearance <mm>`
(> 0) to `route.py`, not only to `route_planes.py` (`route_diff.py` takes it
too). The value is recorded in the `.kicad_pro`, so later steps inherit it;
`-1` allows via-in-pad again. It is not free: on one board, 0.1 mm took 15
vias out of pads for one more via and +42 mm of copper (+7.5 %).

Manufacturing constraints (set to match your fab's requirements):

| Parameter | Default | Description |
|-----------|---------|-------------|
| `--clearance-ceiling 0.1` | - | **Use this in a chain.** The Default net class and every class that asks no more are capped at the value for the run and the project's classes are clamped down to it — the floor the whole chain routes to; on a project an earlier step already lowered, the run stays at that lower value. A class that asks more than the board's ordinary nets keeps its own. (#530) |
| `--clearance 0.25` | board's Default class, else 0.25 | The Default net class's clearance for this run, exactly; other classes keep their own (pairwise, as KiCad grades). Use it only when you mean that exact value — on a lowered project it routes WIDER than the earlier steps did. |
| `--board-edge-clearance 0.5` | board's `min_copper_edge_clearance`, else 0 (= use the copper clearance) | Min distance from board edge (mm) |
| `--hole-to-hole-clearance 0.2` | board's `min_hole_to_hole`, else 0.2 | Min drill-to-drill spacing (mm). An explicit value is used as given, so pass the board's own (Step 2c item 1) |

### Proximity Penalties

Do not set proximity penalties on a first pass, dense board or not. The shipped
values (stub proximity 0.2 within 2 mm, BGA proximity 0.2 within 7 mm, via
proximity 10, track proximity 0, ripped-route avoidance 0.1) were dose-tested
in the #584 corpus campaign and kept as near-optimal on the corpus. Spreading
routes apart is a retry-tier lever: see "Diagnose and Retry". Never combine
track proximity with `KICAD_PROXIMITY_SUM`: sum composition with
`--track-proximity-cost 0.5` measured +419 DRC at the shipped heuristic weight
2.3 (#586).

The proximity costs spread routes from ALL other nets alike. Keeping one group
of signals away from ANOTHER (clocks from analog inputs) is `--keep-away`,
decided by signal type in Step 4c, never as a spreading knob.

## Important Notes

0. **Net-coverage invariant (Step 5b)** - Every routable net must be claimed by a stage. Since #562 the route step takes `"*"` INCLUDING the plane nets, so a route step's exclusions are the Step-2b impedance nets plus, in Step 8's pour-last flow, a net a LATER route step claims (GND, left out of the signal step and claimed by the closing step after the pour). Reconcile them with Step 5b's asserts (every exclusion claimed by Step 2b or a later route step, every Step-2b net excluded), check every poured net also appears in the route step's `--power-nets`, and confirm `check_connected.py`'s unrouted list is empty at the end. This is the guard against a net (e.g. a secondary ground like GNDA) being silently dropped by every stage.
1. **Always check for GND connections** - If a component has GND pads but GND isn't being fanned out, the fanout's own plane-drop vias (#424) plus the route step's in-run finalize will handle it
2. **Fanout ALL non-plane nets** - Use `--nets "*" "!GND" "!VCC"` to fan out all nets except those handled by planes. Do NOT use `"/*"` alone as it misses nets with non-hierarchical names like `Net-(U9-Pad1)`. Unconnected nets are automatically filtered out.
3. **Order matters** - Fanout (with plane-ball drops) comes AFTER the Step 1 bare pour (#424: planes FIRST, so the fill picks up the drop vias while intact and the fragility field steers every later route), then diff pairs, then the all-nets route with the plane nets INCLUDED (#562 — the run ends with the in-run plane finalize, so there is no separate repair step), then optional GND return vias/stitching. Signals route before stitching because stitching vias can relocate around tracks, but a diff pair cannot relocate around a badly placed via
4. **Verify at the end** - Always run DRC, connectivity, and orphan stub checks
5. **Size power nets with the analyze-power-nets skill (Step 4)** - Run it on every board before the plan writes `--power-nets-widths`: it finds power nets by what they connect, not by name, and recommends each one's width
6. **Consider the find-high-speed-nets skill** - For accurate GND return via distance recommendations based on actual component datasheet speeds and rise times, run `/find-high-speed-nets` before planning. The lightweight inline analysis (Step 4) uses net name patterns only.
7. **Stub layer switching is on by default** - The router automatically moves stubs to eliminate vias when beneficial; disable with `--no-stub-layer-swap`
8. **Default layer costs** (`route.py`, no `--layer-costs`) - 2-layer boards default to F.Cu=1.0, B.Cu=3.0 to prefer top layer; on 4+ layers every layer costs 1.0 but an inner one whose pours cover half the board: 3.0 with a ground among them, 2.5 with supplies alone. On **dense** 2-layer boards this 3× back-side penalty can over-bias routing onto F.Cu (top channel exhausted, B.Cu empty, excess vias, stranded pads); if completion is low or the layer balance is badly skewed, **retry with more balanced `--layer-costs` (e.g. `1.0 1.5`, down toward `1.0 1.0`)** — see "Dense 2-layer boards: rebalance layer costs" under Diagnose and Retry (issue #178). On **4+ layer** boards that default forbids no plane, and `bga_fanout.py` and `route_diff.py` take every layer at 1.0: **derive `--layer-costs` from the plane→layer map and keep signals off the ground planes (forbidden, `-1`, on the first route pass; ~3× on the later passes, #1522), with a layer of supplies alone at 2.5 in every pass** so signals stay on F.Cu/B.Cu and the ground stays whole — see "Multi-Layer Boards (4+ layers)" (issue #185).
9. **Schematic sync is disabled by default** - After routing with swaps, offer to re-run with `--schematic-dir` if the user wants to update their schematic
10. **Rip-up and reroute is automatic** - When a route fails, the router automatically rips up blocking nets and retries (up to `--max-ripup` blockers)
11. **Component shortcut** - Use `--component U1` to route all signal nets on a component (auto-excludes GND/VCC/unconnected)
12. **Use --no-bga-zones for difficult boards** - Even when fanout is complete, use `--no-bga-zones` during routing to allow the router to find alternative paths through the dense pin area. This is especially important for 2-layer boards where routing channels are limited.
13. **Windows UTF-8 encoding** - On Windows, use `python3 -X utf8` to avoid Unicode encoding errors when scripts print special characters (like Ω for resistance). Example: `python3 -X utf8 py_router/route_planes.py ...`
14. **BGA/PGA power pins and planes** - When using power planes, BGA/PGA power pins (GND, VCC) connect most efficiently via direct vias to the plane rather than fanout routing. Create planes first, then fanout only signal nets (this is the Step 1 -> 1b order). Through-hole PGA pads automatically connect to planes on that layer; SMD BGA power balls get their plane vias from the FANOUT's plane-drop pass (#424), or are served by direct pour contact where the pour already covers them, and the route step's in-run finalize welds what is left. **Not from `route_planes.py`, which since #562 places no per-pad tap vias and draws no traces (it still places the via features it is asked for: thermal arrays #487, `--stitch-vias`, and the `--add-gnd-vias` of Step 3).** This approach:
    - Reduces routing congestion (power pins don't consume escape channels)
    - Provides lower impedance power connections
15. **Rip-up depth: MORE IS NOT BETTER (measured).** On a 6-board chain A/B, `--max-ripup 5` beat 10 (+0.78 pts completion, 13 fewer connectivity items, 3 boards better / 0 worse) and 20 was worse than 10 — each extra rip level risks a permanent casualty (a ripped victim whose corridor gets taken cannot be restored), and the gains from deep ripping don't materialize because victims can almost always reroute anyway. The optimum sits in 3-5 and wobbles by board (measured: one board monotone-better all the way down to 3, another best at 5) -- the SHIPPED default is 3 (the sets-11-15 holdout showed 5 hurting ordinary boards while helping knob-sensitive ones -- #586); try 5 as a free retry variant on difficult boards (deterministic: keep whichever grades better), and escalate above 5 only as a last resort on a specific failing net, never as the opening move. Do NOT add `--max-iterations` — the router self-budgets (#529 dynamic iterations, default on, up to a 1e7 ceiling while a search progresses); see the note in the routing-step section.
16. **Guide corridors and keepouts are user-drawn** - Never draw `User.1` guide polylines or `User.2` keepout polygons yourself; suggest in words where they should go and let the user draw them, then add `--guide-corridor` / `--keepout` to the plan.
17. **Companion skills** - Defer to `/identify-diff-pairs` (datasheet-based pair detection), `/recommend-stackup` (before impedance/time-matching work), `/diagnose-routing-failures` (after failures), and `/review-routed-board` (final verification) rather than duplicating their logic inline.

## Presenting the Plan

After generating the plan:
1. Show the board summary
2. Explain any special components found
3. List differential pairs if detected
4. Highlight any length-matching or impedance requirements
5. Present each step with the command AND a brief explanation of why
6. Ask the user if they want to proceed or modify the plan
7. Offer to run the commands if approved

## After Routing Completes

### Capture Logs for Analysis

Always capture command output to `/tmp` files for later analysis — **in an
interactive shell.** The `2>&1 | tee ...` form below, and in every example
command in this file, is for running the chain by hand. **NEVER put a pipe in
the emitted `plan.sh`** (Step 10 rule 5): `manifest_to_plan.py` tokenizes pipe
segments into net globs, so a `2>&1 | tee x.log` tail becomes
`nets: ['*', '2>&1', '|', 'tee', 'x.log']` and corrupts the JSON. In the plan
file use a plain redirect, `> /tmp/step.txt 2>&1`, or nothing at all.

```bash
python3 -X utf8 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "*" 2>&1 | tee /tmp/route_output.txt
python3 -X utf8 py_router/route_planes.py input.kicad_pcb output.kicad_pcb --nets GND --plane-layers B.Cu 2>&1 | tee /tmp/planes_output.txt
python3 -X utf8 py_router/check_connected.py output.kicad_pcb 2>&1 | tee /tmp/connectivity.txt
python3 -X utf8 py_router/check_drc.py output.kicad_pcb --clearance <floor> --hole-to-hole-clearance <floor> 2>&1 | tee /tmp/drc.txt
```

(`<floor>` = the manufacturing floor from `list_nets.py --design-rules`, not the
0.2 default — grade DRC at the rule the board's own Constraints + fab capability
define, per #111/#115.)

### Parse Logs for Failure Analysis

After routing, parse the log files to understand failures:

```bash
# Check routing summary (last 20 lines usually have the summary)
tail -20 /tmp/route_output.txt

# Look for failed nets
grep -i "failed\|FAILED" /tmp/route_output.txt

# The run's merged verdict (one line per outermost run; see below)
grep '^JSON_SUMMARY_MIN: ' /tmp/route_output.txt | sed 's/^JSON_SUMMARY_MIN: //' | python3 -m json.tool

# Find specific failure reasons
grep -A5 "FAILED NET HISTORIES" /tmp/route_output.txt

# What the run's joint plan laid, and why it left the others
grep "Plan: \|Plan gives way" /tmp/route_output.txt
```

`/diagnose-routing-failures` ("What the joint plan left") says what each of these
lines means. A net `with no way` is not helped by a lap or a deeper rip-up.

A log can hold several `JSON_SUMMARY:` lines (one per pass, plus the
reconciliation's), so do not pipe them all into one `json.tool`. For the full
merged summary as a file, pass `route.py --json-out FILE`. The big summaries
contain structured data including:
- `failed_single`: List of single-ended nets with NO result at all
- `open_single`: Nets that KEPT a result whose copper still leaves pads disconnected (non-multipoint only). A run is clean only when `failed_single` AND `open_single` are both empty — a board can ship open copper with `failed_single: []`
- `terminal_restores`: `{net: outcome}` for rip victims restored at terminal failure — `full` is the only success; `full_open`/`stub` ship broken
- `open_nets_asked`: the nets every pass of the step left open, asked for once more together with the routes in their way (the `Open nets:` lines); those in `whole` were joined, and every route laid again with them came back
- `stacked_copper`: Same-net duplicate copper KiCad's DRC never flags (disclosure only, not a routing failure). It is taken before the plane finalize; the end-of-run dedup (#162, the `Stacked copper (#162, end of run)` line) then removes the exact same-span copies the run ships, the widest kept, so `check_weird` on the output is the reading of what shipped
- `close_same_net_vias` (#1414): same-net via pairs this run laid with drills closer than `--hole-to-hole-clearance` that the route step could not fold onto one via (#1543: no bridge clears, or the kept via does not span the other's layers); check_drc grades them `VIA-DRILL-HOLE`
- `different_net_crossings` (#1375): different-net tracks crossing on one layer among the copper this run laid -- a short that `failed 0` does not cover; check_drc grades `SEGMENT-CROSSING`
- `failed_multipoint`: List of nets with unconnected pads (includes pad coordinates)
- `blockers`: Per still-failed net, which routed nets wall it off (`blocked_by` with cell counts; #409)
- `pad_pairs_connected`/`pad_pairs_total` + `pad_pairs_open`: Pad-pair routability tallies (PRR = connected/total) and per-open-net outcome — route-time failures are opens; shorts are DRC's domain (#409 follow-up)
- `multipoint_pads_connected` vs `multipoint_pads_total`: Connection success rate

**Read the `JSON_SUMMARY_MIN:` line, not the big ones (#686).** There is exactly
one per outermost run, printed last, and it carries the MERGED tally in under a
kilobyte: `routed`, `failed`, `failed_single`, `open_single`,
`multipoint_deficit`, `pad_pairs_open`, `terminal_restores_broken`,
`min_clearance_used`, `vias`, `main_loop_time_s`, `regraded_nets`,
`escalations` (sizes delivered below what was asked, plus standard->advanced
fab-tier escalations; `design_rules` in `--json-out` names each, and
`--strict-sizes` makes any of them exit 3), and
`finalize_excluded_nets` when the finalize declined plane nets by plan. Its
failure state comes from a re-grade of the board the run wrote, over every net
the run's passes worked on or disturbed (#1069, the `JSON_REGRADE` line), so a
net an earlier reconciliation lap or finalize sub-run left broken stays
counted. A pour net the plane finalize's oracle left with open links is graded
on KiCad's exact fill there, not credited by the router's fill model (#1339;
`--json-out` names it in `regrade.exact_open`). The big `JSON_SUMMARY` lines are several kB each and cover one pass
each — they are forensics, not your read. Four things about it that are easy
to get wrong:

- **It says NOTHING about whether the DRC floors held.** The `.kicad_pro`
  writeback runs AFTER this line prints and reports on its own (in one measured
  log, 23 further lines of it), so a run whose copper is below its own declared
  floor still prints a clean MIN line. `route_summary.py` says so at the
  function that builds it. Read the writeback too — the fab-floor ratchet is
  exactly the defect that hides behind "the summary was clean".
- **`main_loop_time_s` counts the single-ended loop plus the reroute loop and
  nothing else.** Phase-3 taps, rescues, the plane finalize and parse/write all
  sit outside it. Measured on a small in-repo board, it reported a fraction of
  real time in the low single-digit percent — the ratio is the point, the
  absolute pair is a property of the machine that produced it. It is not a
  duration for the run.
- **`status` appears only on a run that legitimately did nothing**, and takes
  exactly two values, `no_valid_nets` and `already_connected`. It says why the
  tally is empty; it is not a verdict about the board. A step whose `--nets`
  holds a poured net never reports `already_connected`: it carries on to the
  plane finalize instead (#1112).
- **`complete` means "a sub-run did not finish", never "a budget expired".**
  `check_floorplan` writes `complete: false` for a grade that left a declared
  channel unmeasured. None of the routing mains can stop early; the one that
  writes `complete: false` is `route_planes.py`, with `status: no_output`, when
  it refused and wrote no board (#1108). The key is read and it is the disclosure that keeps a partial tally from
  being merged into a whole-board one: `route_summary.merge_summaries` forces it
  onto the merged summary when ANY summary it merges carries it (merging is
  otherwise last-wins). A
  hand-read must do the same — `.get('complete', True)`, so an ordinary log is
  unaffected.

### Verify, do not assume

**A note on vocabulary, because this section imports it.** `blocking`,
`quality`, `unrouted` and `broken` are keys of
`py_tools/board_score.py`, not of
`route.py` — `board_score` grades a written board, `route.py` reports on its own
run, and the classification table below reads BOTH. The *ledger* and the
*verifier lens* belong to `py_placer/converge.py`; this skill only needs to know that
`blocking == 0` is not by itself a stop condition.

- **`failed_single` is HALF the answer — read `failed_multipoint` too, and read
  EVERY `JSON_SUMMARY` in the log, not the last one.** (The `JSON_SUMMARY_MIN`
  line and `--json-out` are that merge already done; this is how to read the
  big lines when you need their detail. Skip those a `JSON_LAPS_PUT_BACK:
  {"summaries": K}` line takes back: the K before it tell of laps whose board the run
  did not keep.) A net can fail as
  multipoint while the single-ended bucket is empty, and route.py's in-run
  reconciliation prints a SECOND summary whose buckets differ from the first.
  Measured: a call printed `routed_single: ["QSPI_SD1"], failed_single: []` and
  wrote a board with **0 segments** on that net — which reads exactly like the
  "routers report false success" hazard and was **not** one. The reconciliation
  had re-routed `QSPI_SD2` and reported breaking `QSPI_SD1` in
  `failed_multipoint`, the field the chain was not grepping. A grep of one bucket
  turns an honestly-reported failure into a silent one, and then into a wrong bug
  report against the engine. Grep both, from every summary line:

  ```bash
  grep -oE '"routed_single": \[[^]]*\]|"failed_single": \[[^]]*\]|"failed_multipoint": \[[^]]*' run.log
  ```

- **The routable denominator is ON-BOARD pads, and you do not have to work that
  out by hand.** `board_score` counts a net routable at ≥2 pads while the
  router's own `net_queries.filter_routable_nets` requires ≥2 pads **on the
  board**; measured on one board, 147 against 149, and the two nets in the gap
  (2 pads, 1 on-board each) sit in `unrouted` forever while no router could ever
  route them. `board_score` reports the difference itself as
  `components.unrouted.placement_blocked` and prints it, so read that key before
  reporting an unrouted net as a routing failure.

- **YOUR OWN CHECKS ARE INSTRUMENTS TOO, and they fail the same way.** Every
  rule above is about a tool that can fail two ways and reports one. The greps,
  probes and one-off scripts you write to CHECK those tools have exactly that
  shape, and they are *easier* to get wrong, because a check's failure path is
  the path nobody looks at. The bullet above is one: a grep of a single bucket
  reported a routed net that had no copper.

  Two more, measured, both reporting "the feature is absent" when it was not:

  | what was run | what it actually did | what was concluded |
  |---|---|---|
  | a probe calling `check_connectivity(...)` | that function does not exist | "the branch never fires" |
  | an `awk` section splitter | matched the first of two `===== L5 =====` | "zero render mentions" |

  Two rules:

  1. **Test both directions.** "It reports X when the board is bad" is half a
     check; "it stays quiet when the board is good" is the half that catches
     one wedged shut. A checker you have only ever run against a failing board
     has not been shown to discriminate.
  2. **When a check reports something surprising, suspect the check first.**
     Both rows above looked like real findings. The tell is always the same: a
     result that would require the code to be broken in a way you have no other
     evidence for.

  (Writing a repo *test* rather than a one-off check? The same failure has a
  standard answer there — assert the REASON, not a non-zero exit, and verify
  the input file exists. See **Testing & Verification** in `CLAUDE.md`.)

- **THE SILENT-TIMEOUT FAMILY. Learn its signature, because several
  instruments share it and none of them says the word "timeout" where you look.**
  A long quiet phase after a complete-looking report; an exit code belonging to
  the **shell** rather than the tool; and staged output that leaves nothing at
  the output path on a kill. Measured members:

  | where | limit | on expiry | what you see |
  |---|---|---|---|
  | any main under a shell `timeout`, or any harness kill | the SHELL's clock, never the tool's | the process dies wherever it stood; nothing is flushed and no output board is written | shell `124`/`143`, no `JSON_SUMMARY`, no `JSON_SUMMARY_MIN` |
  | `EXACT_FILL_TIMEOUT` (`py_router/kicad_exact_fill.py`) | 300 s | returns `(None, RefillStatus('timeout'))`; the caller falls back to its own model but is TOLD which of the six causes fired (#713) | a named line saying TIMED OUT, with the elapsed |
  | `ORACLE_DRC_TIMEOUT` (`py_router/kicad_oracle.py`) | 240 s | `None`; the memo of it is CALL-SCOPED, so later rounds of the SAME call stop re-paying the 240 s and no verdict crosses a call boundary (#713) | a WARNING naming the board, and `oracle_reconnect.reason` in `JSON_SUMMARY` |
  | `converge.py record` argv | the OS exec limit (~32 kB) | never execs | shell `126`, **no ledger row** |

  The last two degrade to a fallback with no effect on the exit code -- but
  since #713 they no longer do it with NO failure signal: the exact fill and
  the oracle each name the cause, and the oracle's reaches `JSON_SUMMARY`. The
  older description of this table ("memoises the board so every later step
  skips the oracle too") was itself wrong: that memo's only read sat behind
  an escape hatch nothing set, so it never fired and the real cost was the
  240 s being RE-PAID every round. Two consequences you must
  build into how you run:

  1. **NO MAIN TAKES A WALL-CLOCK BUDGET, AND THAT IS DELIBERATE — BOUND THE
     WORK BY SCOPE.** `--deadline` was removed from every tool by upstream #621
     and passing it anywhere is now an argparse error. The reason is
     determinism: the same board with the same arguments must produce the same
     copper on a slow machine and a fast one, and a clock breaks that — the
     result would depend on the hardware it ran on. So the only clock left is
     the shell's, and it is the wrong instrument. A `timeout` SIGTERMs the tool
     (on Windows `TerminateProcess`, which no signal handler, `atexit` or flush
     can catch), so the partial board is lost, the exit code you read is the
     SHELL's `124`/`143` rather than anything the run computed, and there is no
     summary line to parse. What you have instead are the caps the tools do
     take — every one of them a COUNT or a SET, so the run stays reproducible:

     | to make a step do less work | turn this down |
     |---|---|
     | fewer nets in the search | `route.py --nets` — name the sub-bus rather than `'*'` |
     | a shallower rip-up search | `--max-ripup` (on `route.py` and `route_diff.py`) |
     | a half that closes on a counted plateau | `py_placer/converge.py verdict --flat N` counts RECORDED laps (default 5), and `converge.py record --exhausted <half>` closes one honestly |

     Then run the long step DETACHED and read its log, rather than wrapping it
     in a `timeout` that can only destroy the evidence. Measured, run 9: two
     plane-repair calls, 40 min with `--rip-blocker-nets` and 25 min plain on a
     217-part board, killed both times, no board written either time. The fix
     was a smaller net set, not a bigger cap.

     **A step that has run long is not thereby broken.** Wall-clock is evidence
     about the machine, not about the board; before you touch anything, re-read
     the log for the structured tail, or re-parse the output board. `complete`
     and `status` are not clocks either — see the key notes above.
  2. **Check the row count after every `converge.py record`.** The 126 is the
     shell's, so a caller that does not re-count sees no error and the lap is
     gone. Pass the score as `--score-file`.

  When a step you launched is genuinely long, do not sit on it: the delegation
  half of this rule — never leave a background job unwatched for long, and kill
  a search that stopped improving — is `.claude/skills/plan-pcb-placement/SKILL.md`
  §5's "watch long jobs" stop rule.

### Tune mode (issue #153) — opt-in per-board feedback loop

When the user asks for **tune** (e.g. "plan routing with tune", "tune mode"),
don't just run the standard pipeline once with defaults: close the loop.
After EACH step, read the step's own diagnostics and adjust that board's
options before moving on. Off unless requested — the standard plan stays
deterministic and fast.

Rules of the loop:
- **Bounded, guided adjustment — not a grid sweep.** At most 2–3 targeted
  re-runs per step, each driven by a diagnosed failure mode (the symptom→knob
  table below and the failure-pattern table in Diagnose and Retry). Never
  loosen below the floor Step 4's "Whose rules" decision set: the fab tier
  floor on aspirational rules, the board's own Board Setup minimums on the
  user's own rules (where a descent below them is the user's call, not a
  tuning knob).
- **Signals to read after each step:** the `JSON_SUMMARY` line (failed nets,
  `rescue` block, `single_ended_diff_pairs`/`failed_diff_pairs`,
  `drc_grazes`), the FAILED NET HISTORIES block (`preexisting_blockers`
  hints, `no rippable blockers`, iteration exhaustion), fanout escape
  tallies (unescaped balls), and the route step's plane-finalize
  tap/`ripped`/`STILL FLOATING` reports (the pour itself places no taps since
  #562). `/diagnose-routing-failures` automates most of this.
- **Symptom → knob map** (beyond the Diagnose and Retry table):
  - Fanout drops balls in one quadrant → re-run that fanout with
    `--escape-method dogbone` (`underpad` if no gap sites exist), a smaller
    via from the fab ladder (0.30/0.15 → 0.25/0.15), or different
    `--primary-escape` direction.
  - Signal step fails a cluster of long cross-board nets while an inner
    layer is plane-reserved → revisit the plane→layer map (dense-board
    exception above): free one inner layer, drop its `--layer-costs` entry
    to 1.0–1.5, re-run the step.
  - `preexisting_blockers` hints repeat for the same nets → re-run those
    nets with the hinted `--rip-existing-nets` set (the engine now
    self-escalates once in reconciliation; a manual retry may widen the set).
  - Nets stay open after the signal step, whatever the rules → in the passes that
    follow, give the supplies that have 0.3 mm only by default (no class width, no
    traced current) the signals' `--track-width` in `--power-nets-widths`. On a dense
    two-layer board that room is what the last nets lack; a board that closes without
    keeps them wide, and the finishing command widens them where it can.
  - Power multipoint pads fail inside a BGA courtyard → shrink that rail's
    `--power-nets-widths` entry toward the ball-field width (0.15–0.2) or
    promote the rail to a plane/region and re-run.
  - Diff pairs deferred single-ended → re-run the pairs with smaller
    `--diff-pair-gap`/width/vias toward the fab floor (keep `--impedance`).
  - The route step's plane finalize ships tap failures with fill nearby →
    re-run the route step at the advanced fab tier so smaller tap vias fit
    (or, outside the chain, `repair_planes` with a larger
    `--max-search-radius`).
  - A handful of nets fail on a NOT-saturated board (few failed nets, short
    detours available, failures share a corridor with early-routed nets) →
    give those nets precedence in the one step, on the clean input:
    `--net-priority '<net>:N'`. The run's joint plan then makes their ground as
    many times dearer to the others as N stands above 0. A **failed-first split**
    (first `--nets <the failed nets>`, then everything else) is the old way: each
    half is planned blind to the other (Step 2, "One step for every net"), and it
    names nets, so take it knowingly, if at all: a manifest that names nets
    cannot be A/B'd afterwards, because a replay hands the baseline a rescue
    fitted to its own failures and penalises every engine change that fails a
    different net. An ordinary retry should use `--nets '*'` instead -- route.py
    skips already-connected nets, so a wildcard retries exactly what is still
    broken, and it keeps the run's rip authority: the end-of-run reconciliation
    takes a named blocker of any size inside `--nets`, and outside them only a
    small one with no pour, so a named retry cannot clear a long net in the
    way. Ordering is the cheapest knob but rarely decisive:
    measured on four corpus boards of varying density, an automatic
    failed-first restart NEVER beat the normal order (twice it graded
    worse), so an in-engine restart was tried and removed — only reach for
    this manually when the failure histories actually show corridor
    competition, and expect it to matter on few boards.
- **Explainability:** keep a short tuning log per board — which knob changed,
  the before/after metric (completion / DRC / coupled pairs), and whether it
  helped. Revert a change that didn't help before trying the next.
- **Honest gates:** grade every accepted retry with `check_connected` AND
  `check_drc` at the routed clearance (plus the kicad oracle for final
  boards) — never accept a retry that trades new DRC for completion.

### End every chain on route.py

**A chain's LAST board is what ships, and only `route.py` finalizes planes.**
Since #562 a pour alone connects nothing and `route_diff.py` runs no plane
finalize: a chain that ends on a bare `route_planes.py` re-pour or on a diff
step writes a final board no weld/oracle pass ever verified. That is a PLAN
ERROR, not a tuning choice (set5-0805 evidence: dilemma and ghoul ended on a
bare re-pour and both shipped disconnected; core1106 simply stopped after a
failed retry). If you re-pour or re-run diffs late, ALWAYS follow with a
`route.py` step whose `--nets` covers the plane nets (even `--nets GND`
suffices — its in-run finalize welds and verifies against KiCad's fill, and
since #1112 it does so even when every net already reads connected and the
step has nothing else to route). That closing `route.py` is the repair step;
a standalone `repair_planes.py` is not, because it cannot read the sizes the
chain routed at. (The last command of all, "Finish the board" below, runs
`route.py` on what it pours itself and grades the board after each of its steps.)

**Hand joins are the one exception: they come AFTER the closing `route.py`.**
A join written by hand and checked with
`python3 -X utf8 py_tools/check_join.py <board> <NET> x,y,layer x,y,layer [via:x,y] --keep-staged <out>`
is copper no route step owns, and no tool here locks it, so a later route
step may rip its net and route it again (#1360). The order is: every route
step, a late `route_diff.py` (a skew fix, say) included; then the closing
`route.py`; then the joins, each reading the board the last one kept;
nothing routes after them. Run `check_connected` and `check_drc` again on the
last joined board, since new copper changes how the pours fill. If a route
step has to run after the joins, apply the joins again after it.
`route_plan_check` accepts `check_join.py ... --keep-staged OUT.kicad_pcb` lines after the
final `route.py` and before the finishing command, and only there (R03, R04); a `check_join.py` without
`--keep-staged` writes nothing, and goes in as a commented verification line
like the other checks. The GUI plan form carries no join: `manifest_to_plan`
refuses a kept join by name, so in the GUI apply the joins after the plan
runs. A manifest replay (`redo_stress_test`) runs it as the copper step it is.

### Finish the board: the chain's last command

The autorouter ends every board with steps that need every net laid, and a chain
of yours ends with the same ones, by one command, on the board your last route
step (or hand join) wrote:

```bash
python3 -X utf8 py_router/autoroute.py board_final.kicad_pcb board_finished.kicad_pcb --finish --given board.kicad_pcb
```

`--given` is the board the chain STARTED from, as the user has it: its own tracks
stay as they are drawn, every other may be straightened. Add `--board-rules` on
the user's own rules (Step 4, "Whose rules"): every step of it then keeps them, and
the project. What it does, in this order, each
step graded and kept only where no net more is open and no violation more stands:

| Step | What it does | Why now |
|---|---|---|
| `route.py`, a few passes | only while a net is open: every net once more at the standard sizes, then at the fab floor, there first from the best board; the tracks your chain laid within 2 mm of a pad they shut in are taken up and planned together with its net, those of a pair only where nothing else helps; with a net open even then, one pair is given up whole as the very last pass, the one without which the plan of `route.py` leaves the fewest nets open (none where the plan leaves nothing open with every pair in place: it does not see then what keeps the net open), its two nets laid as single tracks (never one of the user's own tracks, a locked or length-matched one, or one with an impedance, nor a fast one: a memory's strobe or clock, PCIe, USB (but at full speed only), MIPI, Ethernet and the like; a net stays open rather, and it says so. Do the same when you give up a pair yourself): its last lines name that pair and how much of it still runs side by side, tell the user; ships only where it beats your board | the closing repair: several nets have to move at once round such a pad, and a pass of yours lifts one at a time |
| `supply_blocks.py`, then `route.py` on those nets | 4+ layers: each supply that still lies in tracks gets an area on an inner layer where the signals leave room, as designers draw it, and its pads their vias; one that is open still is routed once more, alone, with the signal in its way moved | poured earlier it would be filled again by every step and take the arrays' room |
| `grow_vias.py --holes-only` | each via that a step laid with a finer hole, for want of room, gets the 0.2 mm hole of a fab's standard class where there is room now, and steps aside by up to 0.3 mm for it where it has to, its tracks led on to it; a hole that the edge of a pad cuts steps into the pad or clear of it. One in a pad stays in its pad, the two of a pair go together or not at all, and the board's own vias stay, those of a matched net too | a fab prices the whole board by its finest hole, and what stood in the way is often gone by now; solder runs down a hole at the edge of its pad; the next step leads the tracks to the vias' middles and draws them close round the others |
| `pull_straight.py` | the last look at the tracks: the stairs taken out, of both tracks of a pair too, square corners cut at 45 degrees where there is room, lines moved off the soldered pins they pass, and each track ended in the middle of its pad or via | each lane was laid in the room there was, stepped where its neighbour stepped; round a fine-pitch part the stairs were left until every pin had its copper |
| `match_lengths.py`, only on a board with a length or skew rule of its own, a DDR, a fast pair or a record of what a datasheet asks for | the nets of each such rule drawn equally long, each DDR byte to arrive with its strobe (within 10 ps), the addresses with the clock (within 25), each lane of a MIPI, HDMI or LVDS link with its clock pair (within 10), and the two lines of each fast pair to within 0.1 mm of each other, by meanders in the ground left beside them, single tracks of a memory stepping aside where one of its nets lacks it | how late the last is, and what room is left, is known only now |
| `route.py` for what is still open | each such net by itself, and what stands in its way laid again; only where one has a way as the tracks lie now | the steps above have moved tracks: a ground pin between two fast pairs had no place for its via until their lengths were matched |
| `switch_patches.py` | a patch of copper at a converter's input, its switch node and behind its coil | the whole current runs there, and its net's name says nothing of it |
| `route.py --rails-only` | the power tracks as wide as they fit, with vias to match where a wide one changes layer; and the nets of a net class wider than the Default class, the bus step's lanes among them, at that width where there is room and the lengths stay matched | a step after it would find less room |
| `grow_vias.py` once more | the copper round those holes as wide as there is room, up to the via asked for; a hole that found no place the first time is asked again | the power tracks need the room more; the neighbours have moved since |
| `pour_last.py` | ground on every copper layer that has none, clear of impedance tracks, antennas and connector fingers; above it up to 2 cm² of copper round each tab that leads heat out and lies on another net (a regulator's, a transistor's), and a pour of its own beside each track of a supply that stayed narrower than it can be of use; then more vias in the pads that lead heat or a strong supply into a pour (a chip's exposed pad, a transistor's tab, a supply's pad of 3 mm and more), as many as their size asks for and places are left | what the tracks leave is known now, and a chip on the ground's own side has its pour only now |
| `ground_finish.py --via-size --via-drill` | the ground of the layers tied with vias (`ground_ties.py`): one in each field of it that holds no pad, which the fill would drop; where a signal changes its layer or crosses a cut in the ground and the current that comes back under it has a long way round; where a stretch of ground hangs loose. The ground the chain poured set as far off the other nets as leaves it whole (0.25 mm at most, KiCad's own fill says so), then the ties asked for once more, and its soldered pins joined by spokes; holes that nobody solders, under a chip's cooling pad or round a screw, stay solid, and so do the pins of a part on record as the way in of a supply. A pour the board came with stays as it is, and so does a hole that says itself how it is joined | where the ground lies is known now, and a via is in nobody's way any more; beside a pour at the least distance every millimetre is a place for a short when the board is etched, and a pin solid in the ground of every layer cannot be soldered by hand; a pour that is routed beside has to stand near, so it is the last step |
| `route.py`, only where KiCad's own check finds a net unconnected that ours calls whole, or that has a way as the board lies now and had none when you asked for it the last time | those nets once more, alone, nothing ripped; it lays the links KiCad names, and the ground is finished once more | our check reads a pour off a model of its fill; KiCad has the last word |

**Run it once, as the last command that writes the board** -- after every route
step, every retry and every hand join (`route_plan_check` R22, R23): a step after
it finds less room than it would have had. To route on, go back to the board
before it. Then run `check_connected` and `check_drc` on its output, and
`python3 -X utf8 py_tools/check_orthonormal.py board_finished.kicad_pcb --baseline
board.kicad_pcb --grid-step 0`: every track the chain laid runs at 0, 45 or 90 degrees,
however short, and each it lists is a defect to report. Report its last lines as they stand, whatever the rules: which
rules of the board it was routed finer than and how far (`routed to a fab's limits ...`),
what KiCad finds by the rules the board came with, and each net left open with the rules
that held it. Never report a "0 DRC" alone where rules were relaxed. Where the command was stopped before it
ended, what stands at its output is the best board so far without the last steps: run it again. The finishing command writes
what it did to `<out>.autoroute/plan.json` and prints it as `AUTOROUTE_*` lines;
its `AUTOROUTE_SUMMARY` names the supplies left in tracks thinner than asked of
them (`thin_supplies`) and where (`places`: how long, how narrow, at which pad): one
tight spot, or a pour that wants a second layer; say so in the summary. Under `narrow_feeds` it names each radio line
with a stretch so narrow that it is 10 % and more off its ohms (`under_mm` of `length_mm`, `narrowest_mm`): a neck there is
a fault, laid only where there was no room, so report it with the parts beside it. `fine_vias` names
each via with a hole finer than a fab's standard class drills (0.2 mm), its place and size:
one alone puts the whole board into the dearer class, so report how many are left and where;
where it is a few, a part or a track moved by a tenth of a millimetre there may spare it. On a board with a DDR its last lines say
`DDR memory: SUCCESS`, or `WARNING` with each byte that does not run on one layer with its strobe (which nets, on
which layers, through how many vias) and each net out of time, with the speeds of a DDR3 that AMD's published
limits allow with that (`memory` in the summary; `python3 -X utf8 py_tools/check_memory.py BOARD`
says it of any board): report it, the success as well. A byte over several layers is advice, not an
error: with two layers it cannot be had. Under `memory_timing` it says how far the farthest net of each
group was off before its lengths were matched and is now. Under `lengths_left` it names each net
still out of its limits, in ps and mm (below 0: too short); the log of its step `lengths`
says what stands beside each, and which strobe or clock has gone astray
(docs/matched-lengths.md): report them too. Of the fast pairs `pairs_left` names those whose
two lines are still apart, `round_ways` each line that took a long way round, and
`not_side_by_side` each pair whose two lines run side by side for less than half of their way:
faults of the route that no meander mends, so report them, and where the link matters go back
and route that pair again (`route_diff.py` on its nets alone, first). Under `no_way` it names each net still open that no order of
routing closes, with the pads, keep-outs, locked copper or rule that shut it in: spend no
further route step on it, report it as a finding about the placement or the board. Under
`as_drawn` stand the nets that no track can join as the board is drawn, each with why
and the pads: a pad on another net's (`overlap`: a mistake in the board, report it first),
beside the board (`off_board`), a net between two boards in one file (`boards`), pins that
the schematic leaves unconnected (`no_connect`). They are not in the count of open nets:
name them beside it. In the GUI plan it is the `finish` action, which the converter
makes of this line; by hand it is the Autorouter tab with *Finish only*.

### Both ways, where the user asks for it: the chain once more with the bus step

Only where the user has asked for the board both ways (Step 3, "Buses"); a plan has no
second chain otherwise. `autoroute.py --bus-step-too` routes a board with a bus twice,
without the bus step and with it, and a chain of yours can do the same: the chain runs
without Step 1a, then once more, now with the buses that `--find` lists routed whole
first, and the better board ships. On 25
boards that both ways joined, the one with the bus step took 9 % fewer vias and 5 % less
track, and its board was the better on all but two, which were level.

When:

- **every net is joined**: after the finishing command. The finished board is safe; the
  user may keep it and stop you there.
- **a net is open that another chain may join**, after the all-nets step and its laps at the
  chain's own sizes (Step 2d): then, BEFORE you try finer sizes ("Congestion escalation",
  below) and before the finishing command. On the boards with a bus that were tried, finer
  sizes closed none that was open then, and took up to half an hour. Such a net is not one
  whose pads lie on another net's or beside the board, nor one that pads, keep-outs, the
  board's edge or copper you were given shut in (the finishing command names those under
  `as_drawn` and `no_way`). One that copper of your own chain shuts in counts, and so does
  a net with a ball of an array: the bus step lays its way out anew.

The second chain is a chain of its own, not more steps of the first (R22 and R23 hold of
each by itself), and plan it only when the first one stands so. Tell the user before you
begin it how long the first took and that this one takes about as long, and a minute to an
hour more for the step.

1. From the poured board (Step 1's output) run Step 1a on every bus of the list. Where it
   lays no bus, or the board it hands on is worse than the poured one (a net more open that
   was joined, a violation more), stop here: the rest would be your first chain over again.
2. Then the rest of your chain round what the step hands on (Step 1a, "So:"): the fanouts
   of the arrays it did not serve, the decap pass, the pairs, the route steps, and the
   finishing command above as the last one.
3. Where the first chain had a net open, and now every net is joined, with no violation,
   that board ships, and the first chain ends. Else go on with the first chain, if it is not
   finished, at the finer sizes and through its own finishing command, and ship the better
   finished board: fewer nets open, then fewer violations, then fewer joins lacking; where
   all three are the same, less copper, a via counted as 12 mm of track.

Tell the user that two chains were run, what each came to, which one ships and why. The
step needs OR-Tools (`python3 -m pip install -r requirements.txt`): where it is not
installed, say that the buses could not be tried, and how to install it.

### Retrying a failed net

Re-enter at the FAILING STEP rather than re-running the chain, and read the
router's `Hint:` line before choosing a lever: it names the flag and the
nets, and it is usually right. For the blocker report,
`diagnose-routing-failures` classifies the failure modes. Two things neither
says, and that cost a lap each:

**A scoped `--nets` retry on a net that is ALREADY CONNECTED is a no-op.** The
router has nothing to improve there: the escalation ladder never fires and the
copper comes back byte-identical. (When the scope holds a poured net, the step
still runs the plane finalize and the end-of-run cleanup, #1112, so copper can
be tidied, but no connected net is re-routed.) To change the geometry of copper the router is
happy with, name the nets in `--nets` and pass **`--force-reroute`**: it strips
their copper and re-routes them from scratch (#515); for a differential
pair use `route_diff.py --nets P N --force-reroute`, which re-routes it as a
coupled pair (#1399). `--rip-existing-nets` is
NOT that lever: it only lets the router rip a net that BLOCKS another route, so
a connected net named in both `--nets` and `--rip-existing-nets` is dropped as
already connected and ships unchanged (the run warns "will NOT be re-routed").
Otherwise, route the whole board. Run 20 spent a lap discovering this — a targeted via fix produced
vias at identical coordinates in both boards.

For a file-based pair retry, use `route_diff.py INPUT OUTPUT --nets P N
--force-reroute --preserve-passing --json-out decision.json` with the
original matching options. Use separate input and output paths. The
`improvement_gate` report names the protected records, both measurements
and the selected output. Check `plane_regressions` for added reference
crossings or void length on selected and impedance-controlled signals.
The guard measures existing coplanar declarations on two fresh KiCad fills.
If either fill cannot be verified, it refuses the retry. A rejection copies the original board and siblings
to OUTPUT. The routing tallies describe the attempted route. This file
comparison cannot be replayed as a live GUI step.

**When the hint names a rail or a protected pair, rip THAT ONE, alone** (#1039),
with its `--power-nets` / `--power-nets-widths` in the same call and a
protected pair named exactly. It is a rung of its own between "rip set" and
"grid". The rule against collateral rail rips is about rails ripped as a
side effect, not about the one the hint names. And on a board with pours, the
retry's `--nets` carries the poured nets too (#1032).

**The hint's suggested values are an EXAMPLE, not a derivation — read its
`(current: ...)` tail.** The box-in hint suggests a clearance or track only when
it is narrower than the run's own (`0.15` against a run above it), so on a board
already routing at or below 0.15 the only novel token in the whole sentence is
the grid. The tail tells you that. Whether the grid helps is not guessed from
the hint: it is settled by the one grid A/B below. A failure printed as `ROUTE FAILED - ripping N blocker net(s) (...) did
not free a path` is not a box-in at all: the ladder found blockers, ripped and
restored them.

### Diagnose and Retry

**Soft-cost retry levers (these are RETRY settings — the defaults stay mild on
purpose):**

- **They act on the search alone.** What the run's joint plan lays (`Plan: N of M
  net(s) routed by a plan ...` in the log) is laid as planned whatever these two
  costs say; they price the nets left to the search and the ones it rips. Where the
  plan holds every net, the retry is the same copper: change what the plan reads
  instead (`--layer-costs`, `--via-cost`, the sizes, `--net-priority`).
- **First-choice retry on any struggling board whose open nets the search routed:**
  re-run the failing signal step (or chain) with `--ripped-route-avoidance-cost 3
  --track-proximity-cost 2` and **KEEP WHICHEVER RESULT GRADES BETTER** —
  routing is deterministic and the comparison is cheap. "Better" means
  `check_connected` AND `check_drc` at the routed clearance: never accept a
  retry that trades new DRC for completion. Both levers add DRC on the
  corpus (#584: track proximity 2 measured +119 to +244 DRC across the dose
  grid, ripped-route avoidance 3 +50 DRC). The completion evidence is a
  12-board challenging-chain A/B from 2026-08-03, at heuristic weight 1.9 and
  via cost 50 and before history congestion was on: it improved 8 (top
  gains +6.1 and +4.1 pts, connectivity down on nearly every win), regressed
  2, and timed out 2 (expect up to 2× runtime). Board-type prediction is
  IMPERFECT — a 6-layer RAM board regressed −5.0 — so never blind-apply:
  always retry-and-compare.
- **Do not stack these with `--bga-proximity-cost` or a lower `--max-ripup`**
  — on a single-board combination lattice both measured WORSE than either
  alone (they remove exactly the freedom the corridor pricing needs).
- **Boards routing fine at defaults:** leave everything alone.
- Leave `--via-proximity-cost` at its default 10, up or down: 100 measured
  +15 on the corpus disconnection verdict, and 3 wins / 5 losses / 3
  timeouts on top of the first-choice retry on the 12 hard boards; 1
  measured +63 at the shipped core (#584). Leave
  `--ripped-route-avoidance-radius` at its default (widening it measured
  worse).

After running routing commands:
1. Report how many nets were routed successfully
2. **If routes failed**, invoke `/diagnose-routing-failures <board> <log files>` — it parses
   the JSON summary, failed-net histories, and blocking reports, correlates failures
   spatially, and outputs a targeted retry command. Apply its recommendation. If that skill
   is unavailable, fall back to this table:

| Failure Pattern | Likely Cause | Solution |
|-----------------|--------------|----------|
| "no rippable blockers found" | Route blocked by non-rippable obstacle | Use `--no-bga-zones`; if pads are "boxed in by static obstacles", shrink geometry / finer grid (see "Route signals at the FAB floor by default" below) |
| "Re-route FAILED: no path found" | Ripped net couldn't find new path | Capacity problem (`--max-iterations` self-extends, #529): `--max-ripup`, clearance, or layers |
| Many multipoint pads failed on same component | Congested area | Shrink geometry toward the fab floor (see below); keep `--max-ripup` at ~5 (deeper measured worse) |
| Many failures cluster in one channel/region | Tracks too fat for the channel | **Congestion escalation**: re-route the whole signal step (not just the failed nets) at smaller track/via/clearance down to the fab floor on aspirational rules, the board's own minimums on the user's own (see "Route signals at the FAB floor by default" below) |
| 2-layer board: low completion, via count far above a hand layout, or copper badly skewed to F.Cu while B.Cu sits empty | Default B.Cu cost (3.0×) over-penalizes the back layer | Retry with balanced `--layer-costs 1.0 1.5` (down toward `1.0 1.0`) — see "Dense 2-layer boards: rebalance layer costs" below |
| Routes near BGA boundary failing | BGA exclusion zone too aggressive | Use `--no-bga-zones` |

```bash
python3 -X utf8 py_router/route.py board_prev.kicad_pcb board_routed.kicad_pcb \
    --nets "*" \
    --no-bga-zones \
    --max-ripup 5 \
    2>&1 | tee /tmp/route_retry.txt
```

   Key parameters for difficult boards (especially 2-layer with BGA/PGA):
   - `--no-bga-zones` - **Critical**: Allows router to enter BGA area for alternative paths
   - `--max-ripup 5` (default 3) - More rip-up attempts to resolve conflicts (measured optimum 3-5; deeper loses, see note 15)
   - Do NOT pass `--max-iterations` — self-budgeting (#529) extends hard searches to a 1e7 ceiling automatically; a post-extension failure is a capacity problem, not a budget one

#### Dense 2-layer boards: rebalance layer costs (issue #178)

On 2-layer boards the router defaults to per-layer costs **F.Cu=1.0, B.Cu=3.0**
(best practice #8) to keep most signal copper on top. But with a GND/power plane
already filling B.Cu, that 3× back-side penalty can over-bias routing onto F.Cu:
the top channel fills up while B.Cu sits nearly empty, the router takes long F.Cu
detours that then need a via to reach a B.Cu pad, and on congested boards the
exhausted F.Cu channel strands pads that B.Cu could have carried. This is the
dominant route-quality gap on tight 2-layer keyboard/peripheral boards.

**When to suspect it** (check the `comparison` block `tests/stress/compare_to_original.py` writes against the human original, or
measure per-layer copper length and via count against a reference):
- Strong F.Cu skew — e.g. >80% of signal copper on F.Cu while B.Cu is sparse.
- Via count far above a hand layout (the F.Cu-detour-then-via pattern).
- Low completion with failed pads clustered where F.Cu is full but B.Cu is free.

**Retry with more balanced layer costs** so the router crosses to B.Cu for short
diagonal runs instead of detouring on F.Cu (order matches `--layers`: F.Cu first,
B.Cu second):
```bash
python3 -X utf8 py_router/route.py board_fanout.kicad_pcb board_signal.kicad_pcb \
    --nets "*" \
    --track-width 0.127 --clearance-ceiling 0.1 \
    --layer-costs 1.0 1.5 \
    --no-bga-zones --max-ripup 5 \
    2>&1 | tee /tmp/route_balanced.txt
```
(Mirror your Step 2 net selection and `--power-nets`/widths exactly in these
retries — the plane nets ride the route step in the pours-first chain, #562.)
Start around **`1.0 1.5`** (down from the `1.0 3.0` default); if F.Cu is still
saturated, step to **`1.0 1.2`** or fully balanced **`1.0 1.0`** (fine when a
plane fills B.Cu — signals carve the pour and it reflows around them). This is
**complementary to**, not a replacement for, routing at the fab floor (below): a
balanced layer that's still too fat won't fit the channel either, so keep
`--track-width` thin. Re-route the **whole** signal step, not just the failures (a
victim is blocked by the successful F.Cu tracks already in its channel). Then
compare completion, via count, and F.Cu:B.Cu balance, and keep whichever connects
more pads with fewer vias.

Measured at `--track-width 0.127` (B/F = B.Cu:F.Cu copper-length ratio; both
boards stay 100% connected at every setting — the win is via count and balance):

| board | default `1.0 3.0` | `1.0 1.5` |
|-------|-------------------|-----------|
| 2-layer corpus board A | B/F 0.17, 177 vias | **B/F 1.01, 98 vias** |
| 2-layer corpus board B | B/F 0.19, 102 vias | **B/F 1.85, 59 vias** |

`1.0 1.5` roughly **halves the via count** and pulls the layer balance from a
~6:1 F.Cu skew to near parity (board A's human layout sits around B/F 0.89).
`1.0 1.0` lands in the same neighbourhood — pick the one with fewer vias.

#### Route signals at the FAB floor by default (thin is faster AND more complete)

**Scope: aspirational rules only** (Step 4, "Whose rules does the project
hold?"). On the user's own product rules the board's `min_track_width` IS the
floor: route at it with `--escalation board`, and put any thinner track to the
user as a decision.

**`track_width` and `via_diameter` are NOT DRC floors** (Step 4), and — this is
the subtlety — **the fab floor is NOT the board's `min_track_width` constraint
either.** Three different numbers get confused here; keep them straight:

- **Board `min_track_width`** (from `.kicad_pro`, often 0.2 mm) — the
  author's self-imposed DRC rule. On aspirational stock rules it is often
  conservative; on the user's own rules it is the floor. Note `list_nets
  --design-rules` reports the "Manufacturing floor" line's track as `max(this, JLC
  min)` (labelled `DRC track floor = board min_track_width`), so that number is
  **clamped to this constraint** (0.2) — do not treat it as the routing target
  (that line is right for clearance/via, just not for track). The finer fab
  capability is printed on its own `fine-pitch signal track floor` line, which
  appears only when the fab can go thinner than the constraint.
- **Fab physical track minimum** (JLC ≈ **0.0889 mm / 3.5 mil** standard; **0.127
  mm / 5 mil** is the safe no-extra-cost width) — the actual floor. **This is the
  target.** It can be *below* the board's `min_track_width`: human corpus
  boards routinely route most signals at 0.127 mm, under their own 0.2 mm constraint,
  which is exactly why they fit channels our 0.2 mm net-class tracks can't.

For ordinary signals there is **no benefit to routing fat** and a real cost.
Measured on a 4-layer corpus board (signal pass, same clearance/grid, width only):

| Signal track width | Multipoint nets routed | Pads connected | Time |
|--------------------|------------------------|----------------|------|
| **0.127 (5 mil)**  | **122**                | **360/376**    | **2.69 s** |
| 0.15               | 118                    | 354/376        | 2.93 s |
| 0.20 (net-class)   | 103                    | 323/376        | 6.52 s |

Thinner is **monotonically better on both axes** — more nets complete *and* it
finishes faster (fat tracks cause ripup churn). So don't route fat and escalate;
**route the signal step at the fab floor from the start, and if still congested
go DOWN toward the fab physical minimum** (0.2 → 0.127 → 0.0889), not toward the
board's conservative `min_track_width`. There is no "knee" above the fab floor to
hunt for.

1. **Take the fab floor**, not the board constraint: the fab's physical track
   minimum (JLC 0.0889 mm / 3.5 mil; use 0.127 mm / 5 mil for a zero-cost,
   high-yield default). On aspirational rules, going below the board's
   `min_track_width` is intended here — it's what the human did (on the
   user's own rules it is not; see the scope note above). (Keep DRC honest separately: grade at the clearance
   floor from `--design-rules`; a thinner track only *increases* clearance to
   neighbours, so it never creates a clearance violation.)
2. **Route the whole signal step at that width** (re-route everything, not just the
   failed nets — a victim is blocked by the *successful* wide tracks already in its
   channel, so thinning only the failures leaves the channel full):
   ```bash
   python3 -X utf8 py_router/route.py board_fanout.kicad_pcb board_signal.kicad_pcb \
       --nets "*" \
       --track-width <fab floor, e.g. 0.127 or 0.0889> --clearance-ceiling <floor, e.g. 0.1> \
       --via-size <floor via, e.g. 0.30> --via-drill <floor drill, e.g. 0.15> \
       --no-bga-zones --max-ripup 5 \
       2>&1 | tee /tmp/route_signal.txt
   ```
   A finer `--grid-step` (0.05, or 0.025 AT ≤0.4 mm pitch — a part *at* 0.4 mm
   needs 0.025: "sub-0.4" reads as excluding it, and measurement says otherwise)
   is the complementary
   lever — a corridor that exists geometrically still needs a grid line on it to be
   found; pair it with the thin width at fine-pitch escapes ("boxed in by static
   obstacles"). If still congested, step the width down further toward the fab
   physical minimum and re-route.

   **At a finer size, go on from the best board first.** The same command with that board
   as its input routes only the nets still open, in the time of a second pass, and every
   other net keeps its width. It joins a net that has a way there at the finer size: one
   ground pin closed so in 16 s, where the whole step anew took 862 s and left 24 nets
   open. It joins none that several other tracks wall in: it lifts one net at a time. So
   give it one pass; if a net stays open, run the chain's last command on the best board
   ("Finish the board: the chain's last command", with `--given`): that takes up what
   your chain laid within 2 mm of the pads that are shut in, plans it together with
   their nets, and routes the whole step again only where that does not close the board.
   (`autoroute.py` does so in every chain of its own, at the standard sizes first:
   `route_p2`, `route_floor_on`, `route_floor`, `route_on`, `route_last`,
   `route_unpaired`.)

   **Of any pass but the first, read the `Plan:` line first**: it stands in the log
   within seconds. Where it leaves more nets "on ground another route keeps" than are
   open on your best board, stop the pass: 25 of 27 such did not come to fewer, most
   after minutes. `autoroute.py` ends its own passes there.
3. **Keep only the nets that NEED width wide — by rule, not by sweep.**
   Power/high-current nets stay wide via `--power-nets`/`--power-nets-widths`, and
   impedance-controlled nets keep their calculated width (`--impedance`, or
   `route_diff.py` for pairs). Everything else routes at the fab floor. You do
   **not** need to find which signals are "genuinely congested": there's no reason
   to widen an ordinary signal at all, so the question never arises (and a net that
   passes wide can itself be the blocker of another, so a per-net width guess is
   unsound regardless).

3. **If swaps occurred** (polarity or target swaps):
   - Tell the user how many swaps were made
   - Ask if they want to sync the schematic
   - If yes, ask for the KiCad project directory path
   - Re-run the routing command with `--schematic-dir` added
4. Run verification: invoke `/review-routed-board` (falls back to the raw DRC and connectivity checks)
4b. **Apply the coverage gate (Step 6):** if `check_connected.py` lists any
   fully-unrouted multi-pad net, the board is NOT done — handle each (route or
   pour it) and re-verify before summarizing. Do not present an unrouted net as
   an accepted shortfall.
4c. **Grade the silkscreen.** No grader on the DONE path reads silk
   (`kicad_drc_compare` drops the silk classes by design), so read KiCad's
   own (it can take minutes on a silk-heavy board, #333):
   ```bash
   KCLI=$(python3 py_tools/kicad_cli_path.py)
   "$KCLI" pcb drc board_finished.kicad_pcb --severity-all --format json -o /tmp/silk_drc.json
   python3 -c "import json,collections;v=json.load(open('/tmp/silk_drc.json'))['violations'];print(dict(collections.Counter(x['type'] for x in v if x['type'].startswith('silk'))) or 'no silk violations')"
   ```
   `kicad_cli_path.py` resolves the binary the way the tools do (#1418): a
   stock macOS KiCad keeps it in the app bundle, off PATH, where a bare
   `kicad-cli` exits 127. Report the silk as ungraded only when it exits 1.
   Report each silk class in the summary. The tidy is
   `python3 -X utf8 py_placer/beautify_labels.py board_finished.kicad_pcb board_labels.kicad_pcb`:
   it moves reference labels clear of pads, holes, the edge and each other,
   silkscreen only (copper passes through byte for byte, siblings copied).
   It does not see drawn silk, a part's own outline included, so it can
   trade one overlap for another. Measured: one routed board went from 4
   KiCad silk errors to 0, and another board from 54 to 76 (labels moved
   onto footprint outlines). So grade `board_labels.kicad_pcb` the same
   way and keep it as the final board only when its silk count is lower. It
   moves the designer's labels, too: on a placement the user made, offer it
   rather than run it.
4d. **Deliver a filled copy (#910), last.** The routed board carries zone
   OUTLINES with no fill: KiCad shows the planes empty until they are refilled
   (press B), and plain `kicad-cli pcb drc` without `--refill-zones` reports
   plane-net opens that are not real (`docs/utilities.md` measures 12 on one
   in-repo board). `check_connected` and `check_complete` refill on their
   own, so they never see this. From the verified final board (the labelled
   copy, when 4c kept it):
   ```bash
   python3 -X utf8 py_tools/fill_for_delivery.py board_finished.kicad_pcb -o board_delivered.kicad_pcb
   ```
   It fills with KiCad's own zone filler, copies the siblings, keeps the net
   classes and prints `unconnected (no --refill-zones): N -> M`. The filled
   copy is the deliverable, not a chain step: route nothing further from it,
   since a fill stored before more copper is laid is stale. Exit 1 means the
   fill did not run (it needs KiCad's bundled python) or a net class went
   missing; then say in the summary that the board must be refilled (press B,
   or `kicad-cli pcb drc --refill-zones`) before it is plotted. Keep
   `board_delivered.kicad_pcb` beside the final board when cleaning up (item 6).
   (`route.py --write-fill` fills in place at the end of a route step; use it
   only on a step nothing will route after.)
5. Summarize the final state of the board
6. **Offer to clean up intermediate files**:
   - List the intermediate `.kicad_pcb` files created (e.g., `board_step1.kicad_pcb`, `board_step2.kicad_pcb`, etc.)
   - Ask if the user wants to delete them, keeping only the final output
   - If yes, delete the intermediate files

Example cleanup prompt:
> "Routing complete. The following intermediate files were created:
> - board_step1.kicad_pcb (after the GND/VCC pours)
> - board_step1b.kicad_pcb (after fanout)
> - board_step1c.kicad_pcb (after the decoupling-cap pass)
> - board_step2.kicad_pcb (after the all-nets route + in-run plane finalize)
> - board_step4.kicad_pcb (after GND return vias — INTERMEDIATE, not shippable:
>   the GND-via pass cut the pours it stitched and nothing has repaired them yet)
> - board_step4b.kicad_pcb (after the route.py that CLOSES Step 3)
> - board_finished.kicad_pcb.autoroute/ (the last command's own steps and their logs)
>
> The final routed board is: board_finished.kicad_pcb
>
> Would you like me to delete the intermediate files?"

### A boxed-in net: parameters, until the geometry is at the floor

When a failed net's `blockers` list is empty and the log says it was boxed in
by static obstacles, the default reading is PARAMETERS: stay in routing and
change the grid, the ripup budget or the width, because placement is not the
lever. (`diagnose-routing-failures` classifies the other failure modes.)

That is right only while the geometry still has somewhere to go, and the
rule does not say how to tell. **Read `boxed_in[].geometry` first**: it
carries the grid, clearance, track width and via diameter the run was actually
using. Compare those against the board's own floor — its `.kicad_dru` rules and
the fab minimums — yourself, because no summary key makes that comparison for
you.

- **Geometry still above the floor:** the parameters reading holds. Shrink it, and pair a
  finer grid **with** the shrink rather than spending the grid alone.
- **Geometry already at the floor:** shrinking is exhausted, but the grid is
  not until it has been tried once. **Before calling the box-in a placement
  question, run ONE grid A/B**: the same step at the default `--grid-step 0.1`
  against `0.05` (`0.025` when the boxed-in part's pitch is ≤0.4 mm), sizes
  unchanged, and **keep whichever grades better** (`check_connected`, then
  `check_drc` at the routed clearance). Routing is deterministic, so the
  comparison costs one route. A finer grid does not make a gap wider, but at
  0.1 the router can miss a corridor that exists: on a QFN-56 at 0.4 mm
  pitch (track 0.2, clearance 0.15, `--escalation off`) 0.05 alone
  routed 9 of the 11 nets boxed in at 0.1 (#1765). The sign varies: on the
  same nets at other sizes 0.05 did worse, which is why it is an A/B and not a
  default. Only what is still boxed in on the better arm is a placement
  question. Below 0.05 the gain shrinks, which is why the finer arm is 0.025
  only at ≤0.4 mm pitch: on that QFN-56, 0.025 routed one more net than 0.05,
  and on run 20's board `0.05 -> 0.025 -> 0.0125`, about 40 minutes,
  left `unrouted` at exactly BUSY / Net-(U4-XTAL_P) / SCK at every
  resolution. Note also that "ripup budget" is not a lever here at all — "no
  rippable blockers found" means the blockers are not rippable copper.

## Step 9: Emit the plan as an executable artifact (always)

The plan is not finished as prose — it ships as TWO machine-loadable files
next to the board, so the exact tuned choices replay with no LLM:

1. **`<board>_plan.sh`** — every board-mutating command from the plan, one
   per line, fully quoted, in execution order, env-knob prefixes included
   (the redo_commands.sh format; `tests/stress/redo_stress_test.py` replays
   it verbatim). This is the authoritative form: it carries EVERYTHING,
   any environment prefix and the iteration passes included.
   **Begin the file with an explicit `cd <repo>` line** (not just a
   `# cwd=` comment) so a bare `bash <board>_plan.sh` works — relative
   `py_router/` tool paths fail from any other directory. The replayer and
   the converter below read that `cd` as the commands' working directory,
   as `# cwd=` is read (#1337), and an `export` of a `KICAD_*` knob as the
   env prefix of every later command; other exports (`REDO_*`) are the
   recorder's, and are not replayed.
   **Put a `set -e` line before or after the `cd`**, as `redo_commands.sh`
   has: without it the file's exit code is only its LAST line's, so a step
   that refused to run (exit 2, say a missing input board) leaves a file
   that exits 0 with a final board that step never touched (#1708). R01
   refuses a plan without it (#1735); spell it exactly `set -e`, the one
   form the replayer and the converter skip as a directive. Under it a
   step that exits non-zero stops the file there -- including a kept hand
   join with a finding: carry on from that step's board by hand. (The bus
   step exits 0 whenever it writes OUT, routed or not, Step 1a.)
   **Every board a step reads is the plan's input or an EARLIER step's
   output** (R18 below): a step whose input is its own output path, with no
   earlier step writing that path, has no board to read.
   **Verification commands go in as COMMENTS, never executable lines** —
   the file's exit code is read by executors as the chain verdict, and a
   trailing read-only check that exits non-zero (violations found, or a
   wrong relative path) makes a chain whose `final.kicad_pcb` is perfectly
   good report as failed (measured: half the 15-board wave reported
   rc≠0 from exactly this). The last executable line is
   `autoroute.py ... --finish --given <the plan's input>` ("Finish the board"),
   on the board of the final `route.py`, or of a hand join after it
   (`check_join.py ... --keep-staged OUT.kicad_pcb`, the one exception in "End
   every chain on route.py").
2. **`<board>_plan.json`** — the GUI AI-tab form:

   ```bash
   python3 tests/stress/manifest_to_plan.py <board>_plan.sh -o <board>_plan.json
   ```

   The AI tab's Load button accepts this file and the plan executor runs
   the same chain through the GUI engine path. The topo bus step
   (`awx/route_bus.py`, Step 1a) converts to a `bus` step, every flag kept
   (`--bus` as its `buses`, in order); the GUI runs it on the Bus tab as a
   child process -- the same command -- waits for it and applies its output
   before the next step. The converter refuses a `--find` line (it routes
   nothing) and a `--src`/`--dest` one (name the bus with `--bus`), by name. A command
   its own tool would refuse is named as REJECTED, with every command
   upstream of it that only fed it. Env-only
   knobs do not survive into the JSON — only `--flag` params map to plan
   params, and the converter names each knob it drops; the one a plan of this
   skill may carry is the DENSE map's `KICAD_PLANE_FRAGILITY_LAYERS`. The finishing
   command converts to a `finish` step. What has no step in the GUI is named and left
   out, and the rest converts: `add_rule_area.py` (Step 0), a `place_pose.py` nudge,
   the board's shift, a kept join. Run the first two before the plan and open the
   board they wrote.

A per-board plan file that ever gets improved (a better recipe found on a
later pass) should be REGENERATED through this skill, not hand-patched —
the skill is the tuner; the plan file is its output.

### Then PROVE it, before you run it

```bash
python3 -X utf8 .claude/skills/plan-pcb-routing/scripts/route_plan_check.py <board>_plan.sh --board board.kicad_pcb
```

Read-only, no model in the loop. It evaluates **twenty-three** rules of this
skill that a recorded chain can answer, and REFUSES BY NAME, citing the
SECTION here each rule comes from so you can argue with it at its source.

The same command proves a **judging chain** -- the `{in}`/`{out}` file
plan-pcb-placement 3.7 writes for `judge_seeds.py`, which carries these
commands with each board named by placeholder rather than by path. A file
whose commands name a placeholder is read as a chain, as judge_seeds reads
it: every rule applies with `{in}`/`{out}` as the boards, R01 (the `cd`
line) is not asked, and a chain judge_seeds would refuse is exit 3 (#1592).

**Run `--list` BEFORE you author the plan**, not after it is refused — it
prints them all in a few lines. The five that bite most often are: the
chain ends on `route.py` and, after it, on the finishing command, verification is
commented rather than executable, no pipes, Step 5b's net-coverage `assert`s, and one
cap pass after the last fanout.

Exit **0** checked and clean — proceed. **1** the checker itself crashed:
nothing was proved, so fix the crash and do NOT run the plan. **2** usage.
**3** the plan could not be read. **4** a rule failed. A refusal is not a
malfunction: fix the plan, do not run it. A `NOTE` under a rule is a step the
rule could not decide without `--board` (a size the step would read from the
board's Default net class, say): it fails nothing, and passing `--board`
decides it.

It also PRINTS what it cannot decide, with the tool that owns each — nine
rules need a routed board or a finished run, and an unchecked rule that says
so is honest where a silently absent one is not. `--list` shows both sets
without reading a plan.

### Then run it through its last pair step, and read the pairs

The all-nets `route.py` step is the long one (up to an hour on a large
board), and every `route_diff.py` step runs before it. So run the chain
**through its last `route_diff.py` step first** and read each pair step's
`JSON_SUMMARY` (or its `--json-out` file) before you start the all-nets step
(#1598):

- `failed_diff_pairs`, `single_ended_diff_pairs` and `member_incomplete_pairs`;
- `nets_cut_apart` (`{net: {by, why}}`, the console's `Cut apart:` line): nets still to be
  routed that a pair of this step parted for good. No later step joins them, so give the
  pair another way (a layer, a fanout, a smaller pair) and run the step again;
- for each pair they name, `pair_reports[].failure_reason` (with
  `failure_stage` and `blocking_nets`);
- on a step that matches P to N (`--diff-pair-intra-match`, or a `.kicad_dru`
  skew rule binding the pair), each pair's `intra_pair_matching[].status`,
  read off the shipped copper (#1622).

A pair is ready for the all-nets step when it is in `routed_diff_pairs`, or
in `single_ended_diff_pairs` with `failure_reason` `electrically-short` (too
short for coupling to buy anything). A `member_incomplete_pairs` entry is expected
only when the pair's members are in `single_ended_followup_nets` **by design**,
i.e. `single_ended_followup_reasons` gives them `peeled-terminals` (a `partial`
pair's peeled far terminals) or `electrically-short`: the all-nets step closes
them, and `check_connected` after it says whether it did. The same field also
holds the members of a pair whose coupled route failed (any other reason): that
pair is not ready, whatever the field says.

On a matching step, a ready pair's `intra_pair_matching` status says what to do
next; none of these stops the chain (`/diagnose-routing-failures`, "route_diff
runs", defines them and each `reason`):

- `matched`, `within-tolerance`: nothing.
- `not-matchable` on an `electrically-short` pair: nothing. No copper at this
  step can match it, `delta_mm` stays measured, and it records no tolerance, so
  `check_drc` grades it only under a `.kicad_dru` rule the board declares.
- `skipped` (`ac-coupled-xnet`): nothing at this step. The pair is matched
  end to end with its chain, so read the chain's row in `ac_coupled_xnets[]`
  (`skew_mm`, `tolerance_mm`, `status`), not the per-side `delta_mm`. The
  chain's tolerance is recorded, so `check_drc` grades it
  (`chain-skew-out-of-range`) and `board_score` counts it (#1799); a chain
  over it is a shipped blocker like any other `unmatched` pair below.
- `unmatched` with `reason` `not-measured`, on a pair whose members are in
  `single_ended_followup_nets` with reason `peeled-terminals` (a peeled
  pair): nothing yet. It has no length
  until the all-nets step joins its far terminals, and `check_drc` grades it
  after that step at its recorded tolerance.
- Any other `unmatched`, a chain over its tolerance, and a peeled pair `check_drc` then
  finds out of range: nothing yet. The finishing command draws the short line out on the
  finished board, at the tolerance this step recorded. What it leaves (its `pairs_left`,
  with what stands beside the line) is a skew the board ships out of its tolerance
  (`check_drc` grades it, `board_score` counts it): a shipped blocker, to be carried into
  the report. The step has already matched it again on the copper its cleanup left (the
  record's `rematch`), so `reason` and `delta_mm` say what is left.
- The exception (#1762): a pair in `single_ended_diff_pairs` that `check_drc`
  finds out of range already ships as two single-ended members, so re-routing
  it costs no coupling. One scoped `route.py --nets P N --force-reroute
  --length-match-group P N --length-match-tolerance <tol>` strips both,
  re-routes them and meanders the short one. Without `--force-reroute` a
  connected pair is skipped (its `member_status` reads
  `unmatched_board_copper`). A member the replan routes only partway keeps its
  new, incomplete copper (only one that gets no copper is restored), so run
  `check_connected` after it.

**Do not proceed to the all-nets step with any other pair failure**: a pair in
`failed_diff_pairs`, in `single_ended_diff_pairs` for any other `failure_reason`
(its `not-matchable` status is that failure's), or with a member open that the
next step will not close. Fix it first, at the cost of a pair step (minutes):
`/diagnose-routing-failures` ("route_diff runs") maps each `failure_reason` to
its fix, and a smaller track, gap and via (Step 4) fixes only some of them.
Then run the rest of the chain.

### Stop conditions

Say which one fired. **DONE** is `blocking == 0` **plus** `check_complete.py`
DONE **plus** an independent verifier's PASS (`board_score` exits 0 at
`blocking == 0` even on a board with ten HARD clauses violated, because a repo
checker's clauses are not `board_score` components). The form of
`check_complete.py` that gates follows Step 4's "Whose rules" decision: on
aspirational rules the form without `--authored-from`, with that flag's verdict
reported; on the user's own rules `--authored-from <the board the chain started
from>` (`/review-routed-board`'s Step 5 has both commands). A blocker that is
geometrically unsatisfiable is a finding about the REQUIREMENT and needs the
measurement that proves it. The plateau, "no approach left" and time-cap rules
are `.claude/skills/plan-pcb-placement/SKILL.md` §5.

"This is taking a long time" is not one of them, for the reason given under
the budget doctrine above.

## Step 10: Plan-authoring precedence rules (resolve these conflicts explicitly)

Lessons from a dry-run audit (an agent following this skill end-to-end):

1. **No stackup ⇒ STATE THE NUMBERS, then no impedance passes.** When the
   board has KiCad's default stackup, SKIP every `--impedance` step
   (including the DDR SSTL 40Ω pass) and lead the plan with the
   /recommend-stackup warning. The no-stackup rule OUTRANKS every
   interface-specific impedance recommendation.

   But "skipped, no stackup" is not a verdict — it does not say whether
   authoring a stackup would have helped, and #909 was filed because a run
   skipped impedance correctly and reported nothing a reader could act on.
   Compute the answer instead; it is one call, and it needs no stackup:

   ```python
   import sys
   sys.path.insert(0, "py_router")
   from impedance import achievability_note, tightest_pin_gap
   note, detail = achievability_note(
       pcb, 'F.Cu', 90.0, is_differential=True, spacing=0.15,
       min_pitch_gap=tightest_pin_gap(pcb, [net_id, ...]))
   ```

   It solves against a NOMINAL FR4 stack (`impedance.nominal_stackup`) and
   says so; the detail dict carries `width_mm`, `channel_mm` and
   `channel_over_pin_gap`. On a 2-layer 1.6 mm board with a USB pair leaving
   0.65 mm-pitch pins it reads: *90 Ω needs a 1.13 mm differential leg
   (2.42 mm for the pair) against a 0.33 mm pin gap — 7.4x. Not achievable
   here.* That is the line the plan should carry. `route.py` and
   `route_diff.py` print it themselves when `--impedance` is given on a
   stackup-less board.

   **Do not author a stackup to make the numbers appear.** No tool in this
   repo writes one (the board's author owns it), and a written default would
   only make the width solver print 1.133 mm and clamp it straight back to
   `--track-width` with a "this trace will be ~169 ohm, not 90" warning — a
   stated non-goal turned into a clamp warning.
2. **Populated-array escape:** `dogbone` supersedes the older
   "channel-infeasible → underpad" advice for populated BGAs; underpad is
   for WLCSP/inner-row cases where no inter-pad gap exists at all.
3. **Fanout escape copper must stay OFF any INNER layer carrying a solid
   plane** (e.g. the In1 GND plane) — escapes on the solid plane shred it,
   and the fanout does not avoid poured layers on its own. **The lever is
   `--layer-costs`, not a shorter `--layers`**: one value per `--layers`
   entry, negative = forbidden (#288, whose stated case is "a soon-to-be-
   plane inner layer"). The two are equivalent *as a way to forbid* — a
   negative entry filters the layer out of the engine's list exactly as
   omitting it would — so the reason to prefer the cost vector is that it is
   the same vector `route.py` takes (derive the plane map once, pass it to
   every step), that a positive weight can make a layer expensive instead of
   deleting it, and that `--layers` keeps meaning "the board's copper stack".
   Two limits this rule used to state as absolutes and are not:
   **`--layers[0]` cannot be forbidden at all** — `bga_fanout` raises
   *"The top escape layer (...) cannot be forbidden - edge escapes are
   placed on it"* — and pouring the balls' **own outer** layer is sometimes
   the prescribed fix, not a mistake (see Step 1: when an inner pour cannot
   thread the ball lattice even at the fab floor, the outer pour is what
   connects those pads by direct contact). So this rule binds the inner
   plane layers; an outer-layer pour under a fanned part is a deliberate
   choice the plan states, and the route step's in-run finalize re-pours it.
4. **Write `--no-bga-zones` (plural) everywhere.** Not because the singular
   fails — measured, every one of `route.py`, `route_diff.py`,
   `route_planes.py` and `repair_planes.py` ACCEPTS `--no-bga-zone` too, three
   by an explicit alias and `route_diff` by argparse prefix matching. One
   spelling everywhere is still worth having, and this file uses the plural
   throughout; it is a consistency rule, not a correctness one.
5. **No pipes in the emitted plan.sh.** `2>&1 | tee ...` is for
   interactive runs only — `manifest_to_plan.py` tokenizes pipe segments
   into net globs and corrupts the JSON. Plain redirects or nothing.
6. **`--max-ripup`: 5 on CONGESTED boards** — a deliberately looser test
   than the DENSE tier, and NOT that tier: a ball array to fan out at ≤0.8 mm pitch,
   or >150 nets, with no layer-count conjunct and no ≥100-ball threshold.
   Else leave the default 3. It is looser on purpose: a raised ripup budget
   on a board that turns out not to be DENSE costs some rip-and-retry, not
   correctness, so the cheap test is the right one here. Rule 8's precedence
   clause is about POUR maps and does not reach this rule — which is why
   calling both of them "dense" made a 4-layer/200-net board read as two
   different tiers depending on which sentence you had just read.
7. **A "pair" whose far end is bare test points** may stay in the diff
   step (the peel machinery degrades gracefully) — note it in the plan
   rather than agonizing.
8. **The Step 5a-tuned density gate outranks the pour-philosophy survey.**
   Outer-layer floods, per-zone fragility `=0`, and rail co-pours (a rail
   sharing an outer flood, the DENSE map's item 4) are DENSE-tier moves only;
   a STANDARD board gets Step 5a-tuned's map: inner-only pours, the dominant
   rail poured, up to six rails on a split layer (rule 9), rails past six as
   wide traces (measured, flood boards against the inner-only map: the four
   flood-regressed wave boards all went to 0 opens and 3–5× faster).
9. **Never split more than six rails onto one plane layer** — prefer
   wide traces for the overflow (six measured: one fill island per rail,
   every BGA supply ball on its own rail's main island).
10. **GND-via tail only at high speed tier or above** (from
   `/find-high-speed-nets`) — and when it runs, the chain still ends on
   `route.py` before the finishing command. Low-speed and medium-tier boards end at the Step 2 route (plus
   Step 2d iterations) and that command, with no re-pour tail: the medium tier's 5.0 mm row
   grades return-via coverage in review and does not schedule this step.
   This is the one statement of the rule; the other passages cite it. Return
   vias also need GND on a second layer (Step 3 of the example chain).
