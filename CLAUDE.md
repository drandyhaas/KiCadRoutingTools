# Project Notes for Claude

## Running Python

Invoke Python as `python3` (bare `python` does not exist on macOS and many
Linux distros). On Windows, if `python3` is missing, fall back to `py -3`
or `python` — don't retry blindly. Add `-X utf8` when a script prints
special characters (Ω etc.) to avoid Windows encoding errors.

**On Windows/Git Bash, `export MSYS2_ARG_CONV_EXCL='*'` before any command
carrying NET NAMES.** MSYS2 rewrites any argument starting with `/` into a
Windows path, and **every KiCad net name is `/`-prefixed**: `/+1V1` reaches the
tool as `C:/Program Files/Git/+1V1`. Nothing warns, because a tool cannot tell a
mangled net name from a net that does not exist. Measured: 61 nets passed to
`--ignore-nets`, 4 survived (the four not starting with `/`), and the resulting
render reported 1315 crossings where the truth was 357. It hits `--nets`,
`--ignore-nets`, `--power-nets`, `--rip-existing-nets`, `--keep-away` — every net-name argument
(a `--keep-away` rule at least fails LOUDLY: `/LED_A:/AIN_B:0.3` arrives as
`C:\Program Files\Git\LED_A;...`, which the rule parser rejects).
**The variable is not free**: it also disables conversion for legitimate paths,
so `~/Documents/...` then arrives as an unusable `/c/Users/...`. Pass
Windows-style paths (`C:/Users/...`) in the same command.

## Routing a board

**Asked to route a whole board, use one of the two full-route ways:** run
`python3 py_router/autoroute.py board.kicad_pcb out.kicad_pcb` (no agent: it plans
and runs the whole chain from the board itself; read its `AUTOROUTE_*` lines and
`<out>.autoroute/`, and grade the result), or the `/plan-pcb-routing` skill (an agent
analyzes the board and plans the chain step by step).

**The two ways must do the same.** A step, a switch or a setting that one of them
gains goes into the other in the same change: what `autoroute.py` runs belongs in
`.claude/skills/plan-pcb-routing/SKILL.md` as a command with its reason, and what the
skill teaches belongs in the chain where it can be decided from the board alone. Best
is to put it inside the shared step (`route.py`), so that the command line, the
plugin's Route tab, the autorouter and the skill all have it. A setting that only
`autoroute.py` makes in its steps' environment reaches neither the skill nor anyone
who runs `route.py` by hand. Where one of the two cannot have a thing, both say so.
(Andy, 2026-12-25, after the joint plan of all nets had been in `autoroute.py` alone.)

## Commit only what worked

**Do not commit unsuccessful knobs or code, and do not document unsuccessful
experiments in the repo, unless specifically asked.** A lever that measured
neutral or worse, an opt-in that never earned its default, a test of an idea
that did not pan out -- none of it goes into a commit, a README, a docstring
or a TODO. Record it in memory (the auto-memory directory) so the lesson is
kept, and leave the repo carrying only the code that works and its
description. The one place an UNTRIED idea may live in the repo is a
README's TODO list, as a future thing to try, never as a measurement of
something that failed. (Andy, 2026-09-22, after an audit removed 13,600
lines of such code from awx.)

## Building the Rust Router

Use `build_router.py` to build the Rust router:

```bash
python3 build_router.py
```

This installs the Rust module (a matching prebuilt release binary, else a local build), copies the library to the correct location, and verifies the version. Do not run `cargo build` directly.

**Prefer Python-only solutions; avoid changing the Rust router (`rust_router/`)
unless clearly necessary and agreed.** A Rust change forces a crate version bump,
a `build_router.py --from-source` rebuild, and re-distributing prebuilt per-platform
binaries via GitHub Releases — heavy overhead. When a feature seems to need a Rust
change, surface that cost early and check for a Python-only approach first.

**Important:** When making changes to the Rust router, bump the version in `rust_router/Cargo.toml` and update the version history in `rust_router/README.md`. The release triple is `rust_router/Cargo.toml` + `/VERSION` + `metadata.json` — keep them aligned. **`/VERSION` can lead `Cargo.toml`**: a python-only release bumps only `/VERSION`'s patch and still republishes the current crate's binaries -- which is also the cheapest way to unstick a release whose assets were built from an older crate. A plain `python3 build_router.py` downloads and keeps the release's prebuilt binary when it matches `Cargo.toml`; it skips the download when `Cargo.toml` is ahead of the release tag, and when the tag matches but the asset inside is stale it detects the version mismatch after install and rebuilds from source. Both checks verify in a fresh subprocess: an in-process re-import of a compiled extension reports the previously-loaded library. Before any of that, a checkout whose `rust_router/` differs from `origin/main` builds from source without trying the download, because release binaries are built from main's crate (#615); `--tag` forces a prebuilt. `--from-source` just skips the lookup.

## Testing & Verification

Validate routed boards against the *real* spec, with the right checker — most
"mystery" bugs here turn out to be grading mistakes, not routing bugs:

- **Connectivity is orthogonal to DRC.** A DRC-clean board can be fully
  disconnected (isolated copper has no clearance conflicts). Always run
  `check_connected.py` in addition to `check_drc.py` before calling a route clean.
- **The chain asks no KiCad.** The pours are filled by our own fill (`pour_fill.py`,
  compiled: the islands KiCad's filler leaves, spokes, holes and necks joined again)
  and checked by our own check (`board_check.py`: `kicad-cli pcb drc`'s kinds, words and
  uuids, `check_drc.py`'s rows among them), so a board routes the same with and without a
  KiCad on the machine. **KiCad stays the judge of both**: a change to either is held
  against it board by board (`tests/stress/kicad_drc_compare.py`, `check_complete.py`, and
  a corpus arm is graded by `kicad-cli`), never against itself. A difference is ours to
  mend where ours claims a join or a clearance KiCad does not give, even where KiCad's
  answer hangs on the order of its own lists. What the fill cannot read is named in the
  log of the run. In the plugin the live board is filled by KiCad's own filler.
- **Grade DRC at the clearance the board was actually routed to** — the route
  step's `--clearance` (recorded in `redo_commands.sh`), or the board's
  `.kicad_pro`/netclass — never a guessed/round value. Grading stricter than the
  route used manufactures phantom sub-clearance grazes. `check_drc.py
  --clearance-margin 0.1` filters ~grid-quantization noise (~8 µm artifacts).
- **Routing is deterministic, but outputs carry per-run random UUIDs.** Never hash
  or whole-file-`diff` `.kicad_pcb` outputs to judge determinism — compare
  `check_drc` / `check_connected` counts (stable run-to-run) instead.
- **`route.py` reads/writes a sibling `<output>.kicad_pro` DRC floor.** Re-running
  to the same output path reads it back and silently changes the routing (looks
  like non-determinism; it isn't). For clean A/B comparisons, route to a FRESH
  output path each run (or `rm` the `.kicad_pro` first). The leftover is kept
  (an existing output sibling is never overwritten), but every routing writer
  now WARNS when the output's `.kicad_pro` predates the step and its rules
  differ from the input's (`warn_leftover_output_project`).
- **Never `cp` a board without its `.kicad_pro` (#441).** The sibling `.kicad_pro`
  carries the DRC floor (the Default-netclass clearance/track/via the chain routed
  to). A bare `cp a.kicad_pcb b.kicad_pcb` strands it: the next route step reads no
  project, resolves its floor from the STOCK (looser) netclass, and stamps that over
  tighter copper — so KiCad grades correct sub-floor copper as phantom clearance DRC
  (icepi_zero: a dropped 0.09 floor became 0.10 → 160 phantom grazes). Use
  `python3 py_router/copy_board.py src.kicad_pcb dst.kicad_pcb` (copies `.kicad_pcb` + every
  sibling, self-records into the redo manifest), or copy the `.kicad_pro` too. The
  route scripts WARN when an input board has no sibling `.kicad_pro`.
- **Routers can report false success.** A router's own "routed" tally may come from
  a local/heuristic proxy while pads stay disconnected; re-verify with the
  authoritative, zone/fill-aware `check_net_connectivity` before trusting it.
- **A test's own failure path is the path nobody looks at.** A check that dies
  before it checks anything reports the same non-zero exit as a satisfied guard,
  so **a non-zero exit is not evidence — assert the REASON.** `tests/run_utils.py`
  has `check(argv, refuse='<the reason>', code=N)`, which reports an
  `ImportError`/traceback/argparse accident as a **BROKEN TEST** rather than as a
  guard that held; use it instead of `assert r.returncode == 2`. Likewise
  **verify the input before trusting the output**: `run_utils.evidence(path)`
  refuses a path that is not a real non-empty file, because a check whose input
  is missing tests nothing — and process substitution (`<(echo ...)`) is not a
  file on Windows. Measured: a negative control copied to a temp dir died on
  `ModuleNotFoundError` and was read as "the gate refused".
- **A mutation battery calls `preflight(__file__)` from
  `tests/mutation_anchors.py`, right after its `ROWS`.** A stale anchor then
  refuses in one second instead of reporting BROKEN after the witnesses are
  paid for -- and `mutation_anchors.py` run bare reports every battery's stale
  and NEWLINE-SENSITIVE anchors. The newline case is real on Windows: a
  multi-line anchor against a CRLF file resolves differently depending on how
  the target is read, so prefer a SINGLE-LINE anchor for a `.md` target, and
  read and write with `newline=''` on both sides or a restored file still
  leaves the tree dirty.
- **Read the failure buckets by their real definitions.** `failed_single` = "no
  result at all"; `open_single` = a KEPT result whose pads are still disconnected
  (non-multipoint only — a multipoint shortfall is already the pad deficit). A
  verdict is `len(failed_single) + len(open_single) + pad-deficit`. Reading only
  `failed_single` + the deficit is how a
  board shipping open copper reports `failures=0`: a NON-multipoint open net
  contributes to neither term. `terminal_restores` names rip victims restored at
  terminal failure with their outcome (`full` is the only success; `full_open`
  and `stub` ship broken). `stacked_copper` discloses same-net duplicate copper
  KiCad's DRC will never flag — the writer drops exact via re-emissions before
  writing, the end-of-run dedup (#162) keeps only the widest of same-net
  segments stacked on one span (locked and held copper left alone), and
  whatever still stacks (e.g. two same-net barrels at one point with DIFFERENT
  drill/size, which is a fab question, not a bookkeeping one) is named in the
  summary rather than shipped silently.
- **Net classes are RESPECTED (PR392); `--clearance` sets the DEFAULT class and
  `--clearance-ceiling` caps every class that asks no more than the board's ordinary
  nets (#530 decision 2, replacing #439's implicit switch).** The router honors KiCad's pairwise `max(classA, classB)` between nets of
  different classes — including copper routed earlier in the SAME call (in-run) —
  pricing each foreign obstacle at `config.obstacle_clearance(net_id)` (see
  `docs/api-routing-config.md`). `route.py` / `route_diff.py` / the plane scripts
  **always auto-read** every net's class clearance from the sibling `.kicad_pro`
  (override with `--net-clearances FILE`, a JSON map from net names to
  millimeters). All-Default boards are inert. On the
  ROUTING CLIs and the GUI routing tabs:
  - **`--clearance X`** → the Default net class routes at X this run (above OR below
    the board's Default class; it is written back lower-only). Other classes route at
    their OWN clearance, honoured, as KiCad's own router does. GUI: the Min Clearance
    override alone.
  - **`--clearance-ceiling X`** → every class (Default included) is capped at
    `min(its class, X)` in the map and the `.kicad_pro` writeback clamps every class
    DOWN to it, so KiCad grades exactly what was routed — the "stock classes are
    aspirational" workflow. **But a class that asks over a tenth more clearance than
    the board's ordinary nets, a high voltage or a power input, keeps it** in the
    route, the pours and the project (`fab_tiers.asks_more`). GUI: the **Clearance ceiling** checkbox with Min Clearance.
    X holds the PHYSICAL fab floor as `--clearance` does (`enforce_fab_floors`, the
    GUI's `_class_ceiling`, #1691), so it lowers no class below that floor; a class
    the board declares below it stays as declared, as the Default class does. A
    plan's end-of-plan write reads which of the two branches each step that ran
    took from the step's own flags, never from the Min Clearance box (#1698).
  - **Both omitted** → base = the board's Default class, else
    `routing_defaults.CLEARANCE` 0.25; classes preserved.
  - **In a CHAIN, pass `--clearance-ceiling <floor>`, not `--clearance`.** The
    ceiling reading (`min(project's Default class, value)` for the run, every
    class capped but those that ask more) is what a bare `--clearance` did before #530, and a late step
    saying 0.2 on a project an earlier step lowered to 0.1 then keeps routing
    at 0.1. A bare `--clearance 0.2` now routes at 0.2 there, which is wider
    than the chain's own floor -- measured on the sets 1-5 corpus as +28 real
    DRC / +83 open nets (arm E vs arm D, 2026-09-03). The recorded manifests
    were rewritten to the ceiling on their routing steps that day, and the
    routing skills pass it; `tests/stress/ab_replay_grade.route_clearance`
    reads either spelling.
  - **Sizes and escalation (#857/#530):** `--fab-tier` / `--escalation` default to
    `auto` / `fab` — the standard floor escalating to advanced when a fan-out, plane
    tap or last-resort via cannot fit, and descents allowed below the board's Board
    Setup minimums and net classes to the tier floor, never below a custom rule
    of its `.kicad_dru`: a net that cannot complete above one is left open and
    the rule named (`JSON_SUMMARY.design_rules.held_open`). Completion first, DISCLOSED: every
    narrowing is in `JSON_SUMMARY.design_rules`, the end-of-run `Design rules [...]`
    line and `--strict-sizes` (exit 3). `standard` / `advanced` are HARD tiers and
    `board` / `off` the bounded policies, opt-in. **The two defaults live in
    `routing_defaults.py` (`FAB_TIER`, `ESCALATION`) and nowhere else** — the CLIs
    read them through `fab_tiers.DEFAULT_TIER` / `DEFAULT_ESCALATION`, the GUI
    controls select them from the same constants. An explicit `--track-width` /
    `--via-size` / `--clearance` is drawn as asked, floored only at the PHYSICAL fab
    floor; a request below a stock Board Setup minimum marks that minimum stale for
    the run (said so on the console) rather than being pinned up to it. When the
    physical floor DOES pin one value of a via pair -- explicit, or the
    Default class's when none is given -- the size also grows to hold the
    board's declared `min_via_annular_width` (#2113; one rule for both
    fronts, `fab_tiers.resolve_via_pair`, which `enforce_fab_floors` and the
    GUI's `_effective_via_size` call); a pair that needs no pin is drawn as
    asked. For an EXPLICIT pair (both `--via-size` and `--via-drill`, or
    both GUI via override boxes) the ring held is max(fab ring, min(declared
    ring, the pair's own `(size - drill) / 2`)): a declared ring above what
    the pair asked for is stale for the run. A class-filled or self-sized
    pair holds the declared ring, and #1775's raise, `drop_stale_board_floors`
    and the descent floors do not change. The other
    exception is a `.kicad_dru` `track_width` rule (#2014): where a layer's rule
    window excludes the explicit `--track-width`, the net draws it clamped into
    that window on that layer (down to the rule's max; up only to a CUSTOM
    rule's min), as KiCad's router treats a custom size against a rule.
    **Every step that picks a width obeys the same window (#2084)**: neck-down,
    stub layer switches (apply, revert, legality and the file rewrite), the
    power-width channel and pad taps / dog-bone rescue all clamp through
    `GridRouteConfig.rule_width_bounds(net, layer, w)`; none may choose a width
    on its own. Rules no step obeys are listed at start
    (`DesignRules.unmodelled_rules()`); `KICAD_RULES_STRICT=1` refuses the
    risky ones.
  - The PLACEMENT CLI `place_fanout_clearance.py` keeps its `--clearance` = ceiling
    contract (#768/#769, pinned by its test family); the GUI fanout tab prices that
    ceiling from the Min Clearance override alone (`placement_clearance_ceiling`).
    Both fronts hold it at the PHYSICAL fab floor for the board's layer count, or
    `--fab-overrides`' (#1699), since it is written into the project the later
    steps read; a class the board declares below that floor stays as declared.
  - **`place_fanout_clearance.py` obeys the same two branches (#768/#769)**, and
    it is the only PLACEMENT step that does, because it is the only one that
    lays copper (the #313 via nudge) and therefore the only one that writes a
    DRC floor back. The ceiling caps the NETCLASS tier only -- a `.kicad_dru`
    rule and a pad `local_clearance` outrank it, since the writeback clamps
    neither. The project is written in EVERY exit path including the zero-move
    one, so a run that legitimately moves nothing still ships the spec it was
    graded against -- but its size floors follow only the copper the pass laid
    or moved (#1578), and `--no-fix-drc-settings` writes nothing and carries
    the input's siblings through. `grade_pad_legality` and `quench` keep the uncapped
    `max(base, netclass)` semantics: they write no project, so the class they
    price at is one KiCad will still enforce. With `--intent` (#1067) it also
    holds the intent's decap limits through the quench's own tether gate
    (`quench.TetherGateView`, QuenchState's methods bound, not copied) -- a
    ladder: a cap whose every clear pose breaks a claim clears the copper
    anyway and the claim is named (`decap.broken`); a gated run that broke
    a claim or left a cap grazing is compared with the same pass without the
    gate and the better kept by (unresolved grazes, decap claims made worse)
    (`decap.compared`, so on that key `--intent` never ends worse) -- and
    discloses the decap grade from the ENGINE so the GUI's `cap_intent_path`
    gets it too.
  - `--hole-to-hole-clearance` / `--board-edge-clearance` work the same way: omitted →
    the board's own `min_hole_to_hole` / `min_copper_edge_clearance` constraint (via
    `list_nets.resolve_cli_floor`, where a declared 0 reads as unset), else the fixed default.
- **A board may DECLARE what it is for (#711), in a sibling
  `<board>.design-brief.json`.** Placement otherwise infers everything from the
  board: `emit_intent` is "a starter intent READ OFF the board", and every
  connector's edge is guessed from its current pose by `_nearest_edge`, which is
  the only source of an edge in the toolchain -- except on a PILE, where no
  UNLOCKED part's pose is read (#1103: `context.pose_claims_withheld`). The brief is the channel for the
  facts a board file cannot contain -- which connectors are user-facing, which
  edge each belongs on and **where along it**, what the enclosure forbids. It is
  auto-discovered by `check_floorplan.py`, `board_brief.py` and `board_context.py` the way
  `kicad_dru` discovers a `.kicad_dru`, carried by `copy_board.SIBLING_EXTS`
  (which every other sibling-copy site now imports), and **compiled** into the
  existing intent by `check_floorplan --emit-intent` rather than being a second
  constraint system -- every clause lands in an intent key the grade reads (`edge_connectors`,
  `keepouts`, `proximity`, `arrays`, `fixed_poses`, `keep_away`, `assembly`, `covers`, `heights`, and
  `blocks` from a `cans[]` row), and the placement CLIs receive
  it through the `--intent` they already take rather than through a flag of
  their own. (Unlike `.kicad_dru`, which EVERY routing step reads, the brief is
  read by those tools and reaches the rest as a compiled intent -- with ONE
  exception, #1253: its `keep_away` list of route.py `AGG:VICTIM:GAP` rules is
  ALSO read by the routing engines, `batch_route` and `batch_route_diff_pairs`,
  the way `.kicad_dru` is (input_file, else `PCBData.source_path`), through
  `keep_away.resolve_keep_away`, and added to any `--keep-away` with no flag
  or GUI control; the run prints `Keep-away: N rule(s) read from the design
  brief`. `create_plane`'s stitch pass (`--stitch-vias` / the fence, #2066)
  reads them the same way and gates each via site on the band
  (`keep_away.ViaBandGate`), since it has no cost search to price one in.
  One declaration, two readers through one parser
  (`keep_away.brief_rule_rows`): check_floorplan grades it pad edge to pad
  edge on the placement, WARN unless `severity` promotes it, and the placer
  does not read it.)
  `--brief PATH` overrides, `--no-brief` is the OFF arm,
  `--require-brief` refuses a grade with nothing declared behind it. On the
  `--intent` path it reports DRIFT instead of merging, because the graded
  document must be the file the caller pointed at. "I do not know" is a first-
  class value: `"unknown"` (the author looked) is reported apart from an absent
  key (nobody looked), and neither is ever guessed. `envelope`, `outline` and
  `height` are refused BY NAME -- the outline is not ours to change, and nothing
  in the placement stack grades a BOARD-WIDE height limit (heights are judged
  per part and per area: which part fits under which, a declared `covers[]`
  body, a keep-out's `max_height_mm`, #1443), so a declared one would grade
  nothing at all. See `docs/design-brief.md`.
  **Since #959 the connector declarations COMPILE** (`design_brief.
  compile_with_consequences`, which `check_floorplan` and `board_brief` call,
  so emit, grade and drift see the same clauses).
  `edge_mount` / `through_edge` compile to a 0.75 mm setback, read on the drawn
  body for an edge-mount part or an edge receptacle (a class `user_facing`,
  the emitter or a declared edge assigns) and on the courtyard otherwise. A vertical mount is exempt from the receptacle seat.
  A perpendicular cable plus `user_top_side` compiles to an advisory face.
  A declared `cable_envelope_mm` compiles to a keep-out, off a FILE-locked
  part only. Each derived number is labelled `derived_default` rather than
  passed off as a declaration. `mechanical.json` beside the board is read the
  same way (`--mechanical` / `--no-mechanical`): reconciled against the brief
  and the outline, value by value with an authority, and compiled into
  grade-only anchors, whose refs must be locked -- or named, unlocked,
  by an intent `fixed_poses[]` entry at the declared pose (with its `rot` where the
  file has one), which `place_simple` seats and holds (#1054).
  `docs/floorplan-intent.md` has the authority table.
- **A via or track on another net's pad is ripped by the route step that owns
  its net (#1680).** `batch_route`'s `pad_contact.rip_pad_contacts` runs before the
  already-connected filter: the copper of a net in `--nets` goes with its stub
  and the net re-routes clear of the pad. Out of scope, locked or protected, it
  stays, and every route run's end says so on the board it ships
  (`pad_contacts`, and `pad_grazes` for copper inside a pad's clearance, in
  JSON_SUMMARY_MIN and `--json-out`; `check_complete.py` names the shorts). The
  clearance step's own last rungs, in order: the stuck cap's search, one other
  mover, or a chain of them, moved to clear poses to make room (`made_room`, #1681), then the via
  nudge, at the via's own size and then at the next smaller ones the board's via
  rules allow, whose landing below the board's `min_hole_to_hole` leaves the part
  unresolved and named (`below_hole_floor`, #1686; left where it stood, that via
  was measured a short).
- **Protected nets (#521): matched groups and routed diff pairs are recorded in
  the sibling `.kicad_pro`** (`kicad_routing_tools.protected_nets`, written next
  to the DRC-floor writeback, carried down chains by the project copy) and later
  steps will NOT rip them: `--rip-existing-nets` globs skip them (printed
  exclusion) and plane-repair `--rip-blocker-nets` never picks them as blockers.
  The override is naming the net EXACTLY (no glob) in `--nets` or
  `--rip-existing-nets` — there is deliberately no CLI flag or GUI control.
  **The whole `kicad_routing_tools` namespace (these records and the ones
  below) also lives on the board**, as a top-level `(property
  "kicad_routing_tools" ...)`: KiCad's own project save rewrites the
  `.kicad_pro` from its load-time copy and drops whatever a GUI run wrote after
  load. Every reader takes the newer copy by `records_rev` and every writer
  goes through `py_router/tool_records.py`, never straight to the project JSON.
  **The board copy does not survive a plain `SaveBoard` on newer KiCad (#1906)**:
  it replaces a board's properties with the project's text variables before
  saving. So every pcbnew save in this repo goes through
  `tool_records.save_board`, which writes the namespace back to the file and
  the live board (an AST check holds every `SaveBoard` call to it); the
  user's own save in such a KiCad is not covered.
  Rationale: a retry step once ripped a whole DDR match group and rerouted it
  unmatched (allwinner_h3_ddr3, 40/41 nets unmatched, one net stranded).
  **KiCad-LOCKED copper** (`segment.locked`/`via.locked`, both parse paths) makes
  its net never-rippable with NO override. **Impedance declarations** persist
  the same way (`net_impedance` key: ohms/differential/pair_gap/coplanar_gap):
  impedance nets stay rippable, but a later step touching them without
  `--impedance` recomputes the same widths from the stackup and applies them
  per-net (config `net_layer_widths`; route_diff reapplies call-level, one
  spec only). A `declare_only` record (`--impedance-declare-only`, #1630) is the
  exception: it records the target for `check_impedance` to grade and changes
  no copper, in its own step or any later one. **Pour-served balls (#678)** persist the same way
  (`pour_served_pads` key: `"REF.PAD"` -> net/layer/how): the BGA fanout's
  pour-direct promises a ball will be served by fill contact instead of a
  drop via, and the route step's in-run plane finalize audits every promise
  against the exact fill AFTER routing (`pour_promise.py`), re-audits the
  shipped board, and discloses the populations in
  `JSON_SUMMARY.pour_served` -- the post-route half of #662's connectivity
  contract. **The AUDIT is always on; the WELD is opt-in**
  (`KICAD_POUR_PROMISE_WELD=1`), which turns a carved-off ball into a custody
  link anchored at the ball plus a promise-scoped oracle pass. It is opt-in
  because a weld that changes copper has not cleared the bar for a default.
  **Corpus A/B, 2026-09-04** (sets 1-5 on Modal, 72 boards complete in both
  arms at one commit): real DRC **21 vs 21**, unconnected nets **86 -> 85** --
  one board better (orangecrab, which carries 180 recorded promises), **none
  worse**, out of 16 eligible boards (BGA fanout + planes). Positive but under
  the two-board bar. (Then the links came from KiCad's own fill and check, which
  name other ends from run to run, and two replays of identical code differed by
  more than that. Both are ours since 2027-01-02 and say the same each time, but
  one replay still tells of one board: **grade a plane / oracle chain change by a
  corpus A/B, never by one replay pair.**) Same rule
  as `KICAD_ORACLE_SUMMARY`: disclosure may depend on the environment, copper
  may not. No CLI flag and no GUI control either way.
- **Per-layer clearance comes from the board's `.kicad_dru` (#498) and OUTRANKS
  `--clearance`.** KiCad stores layer-scoped clearance in custom rules
  (`(rule x (layer inner) (constraint clearance (min 0.15mm)))`); netclasses can't
  express it. **Every routing step** auto-reads the sibling `.kicad_dru`
  (`kicad_dru.install_layer_clearances`; engines without an `input_file`
  discover it via `PCBData.source_path`): signal, diff pairs, the pour step,
  the route step's in-run plane finalize (taps, region joins, reconnects),
  BGA/QFN fanout (QFN swaps
  its single escape layer exactly; BGA floors its scalar at the largest rule
  on its escape layers — conservative, tighten-only), the oracle sub-routes
  (config clones carry the map), and nested reconciliation sub-runs (the
  parent forwards its resolved map — the output's dru sibling doesn't exist
  yet mid-run). **Replacement** semantics — a rule
  value replaces the net/class pair clearance on its layer, tightening or
  relaxing, exactly like KiCad's own precedence (custom rules outrank classes;
  only the fab floor pins them up). There is deliberately **no CLI flag and no
  GUI control** — the rules file is the single source of truth; `check_drc` and
  the staged kicad-cli grade read the same file, `copy_board`/
  `fix_project_for_output` carry it as a sibling, and the DRC writeback caps
  `min_clearance` at the smallest rule so a relaxing rule isn't floored away.
  **That cap, and #530's pad-override cap, reach `rules.min_clearance` ONLY
  (#900)** — the net classes carry the clearance the board was routed to. They
  used to share one key, so one part with a 2 mil pad override turned a
  requested `--clearance 0.15` into a 0.0508 board, which the next step then
  read back as the board's own Default class. Both caps are also
  RECORDED (`kicad_routing_tools.pad_override_min_clearance`, both fronts,
  #1369/#2060), so `--escalation board` reads the board's own minimum rather
  than one part's override, or a rule that binds only its own items, as the
  board floor.
  Grade a ruled board with plain `check_drc.py` (it auto-reads); a hand-rolled
  checker that ignores the dru will manufacture phantom flags on relaxed layers
  and miss real ones on tightened layers.
  **An `edge_clearance` rule (#1678) installs at the same chokepoint**
  (`design_rules._install_rule_floors`, no flag, no control): it replaces
  `--board-edge-clearance` for the tracks and vias it binds, tightening or
  relaxing, pinned up only at the fab floor, and `check_drc` grades KiCad's value.
  **Its `(layer ...)` clause scopes a zone's gap and nothing else**: kicad-cli
  10.0.6 evaluates a pad, track or via at no layer, so `(layer inner)` binds an
  F.Cu track too (a condition term such as `A.Layer` does read the item's layer).
  `config.board_edge_clearance` is then the STRICTEST floor of any net, for every
  one-number reader; `config.edge_floors` (`design_rules.EdgeFloors`) holds each
  net's, the shared band is each kind's lowest, a net above it gets the rest while
  it routes (`net_keepouts.derive_edge_bands`), and `config.board_edge_declared`
  is what the DRC writeback records.
  **A clearance rule naming one part (#2071)** -- `B.Reference == 'C12'` or
  `B.memberOfFootprint('C12')` -- becomes keep-outs round that part's pads at the
  same chokepoint (`net_keepouts.derive_part_clearance_keepouts`, the resolver
  deciding nets and layers) and check_drc grades it pair by pair.
  **A clearance or `track_width` rule conditioned on a part's courtyard**
  (`A.insideCourtyard('U1')`, `intersects...`, the Front / Back forms, an
  OR of them, or for a clearance the same asked of A AND of B) is a REGION of
  the rule-area reader (#1843,
  `area_clearance.courtyard_eligible`): the courtyard outline on the rule's
  layers, the rule's clearance replacing the class values inside it, as
  check_drc and KiCad grade it by position. A region's `track_width` rule is a
  window on both sides: a track may neck to its width where that is narrower
  than the run's, and where its `min` is above a width the run draws the
  region's keep-outs reserve the wider track and the run's tracks are drawn at
  the minimum inside (`raise_tracks` per route, `raised_run_copper` in the
  cleanup pipeline and the end-of-run pass; the smoothing pass checks a
  shortcut at that width, `AreaClearance.drawn_sizes`). `raised_run_copper`'s
  copper reserved no wider track, so it widens a piece only where it keeps its
  clearance that wide as KiCad grades it (no shortfall beyond its DRC epsilon,
  `net_queries.kicad_grades_shortfall`); the rest stays narrow, and every track the run ships
  below a minimum is named in `JSON_SUMMARY.area_width_shortfalls`. The fan-out
  engines, the QFN lattice included, floor their one clearance and one width at
  the regions the part's pads stand in (`area_clearance.part_region_floors`),
  tighten-only, and no rung of the lattice's ladder goes below the minimum
  (`part_rule_width_minimum`). The bus step does the
  same per group of buses (`route_bus.region_sizes`: its lanes, escapes, ties
  and router buses at the regions its parts stand in, a served array's pair
  teeth at that array's), and the region's minimum rides in its rules
  (`Rules.track_floor`) so that no rung of its escalation and no neck of its
  own goes below it. A condition with any other term is not routed to and is
  reported.
  **Via rules (#1676) are read at the same place.** `DesignRules.via_floors` is
  what binds a via (condition, and the project's `rule_severities`); a step given
  no explicit via starts there (`via_from_class`), and `fab_tiers.escalation_rungs`
  raises every rung to them under every policy; the
  via-in-pad clamp holds a shrunk via to them wherever a via of its size can
  meet them (`fab_tiers.drill_meeting_rules`, #1727). No descent goes below a
  rule: a net that cannot complete above it is left open, and
  `design_rules.held_open_rows` names the rule in `JSON_SUMMARY.design_rules`;
  `design_rules.disclose_step_rules` names every rule a step's copper breaks.
  **Why clamp on a ceiling:** stock net classes are largely *aspirational* — corpus and
  real boards route below them, and even the human-routed references violate their own
  class (zynq: 499 clearance violations at its 0.2 class, routed ~0.1), so keeping the
  stock class in the output manufactures phantom sub-class DRC on copper routed
  correctly at the fab floor. Helpers: `list_nets.board_default_netclass_clearance` /
  `board_constraint`; the GUI mirrors this with per-floor **override checkboxes** (Track Width / Min
  Clearance / Via Size / Via Drill / Min Hole Clearance / Min Edge Clearance — unchecked =
  use the board's own value, checked = the entered value; a checked Min Clearance sets
  the Default class, the CLI's `--clearance`, and the separate **Clearance ceiling** box
  caps them likewise, the CLI's `--clearance-ceiling`). The old `--clamp-netclasses` **and**
  `--no-clamp-netclasses` flags were replaced by `--clearance-ceiling`.
  `--net-clearances FILE` gives explicit per-net control. Grade multi-class
  boards at the netclasses that survived (`kicad_drc_compare._staged_copy`).

- **The whole suite is `python3 tests/run_all.py`, and it fans out onto Modal.**
  ~2000 files, more than an hour of one laptop -- so on battery, or when you just want
  the answer, use `modal run tests/stress/modal_suite/run_all_modal.py`
  (default 50 shards, about the length of the slowest shard). `--shards N`,
  `--filters "908 910"` for one family, `--fast` for the unit lane.
  `run_all.py --shard I/N` does the splitting, so a local run and a 50-way
  fan-out cover the SAME set -- the driver never globs `test_*.py` itself.
  Shards are packed on the measured wall seconds in the COMMITTED
  `tests/run_all_durations.json` (refresh it with `run_all_modal.py
  --write-durations`, which refuses a red run, and commit it when the cost
  shape moves), and a test of independent rows may declare `RUN_ALL_PARTS = N`
  and take `--part I/N` to run as N units. No packing beats the slowest
  single unit, so that unit is the fan-out's floor.
  Three things that decide whether you can trust the result:
  - **The verdict is each shard's own exit code, never the parsed counts.** A
    container that OOMs prints no summary line at all, so a driver deciding on
    counts would read that silence as zero failures. A shard that never
    reported fails the run and is named.
  - **The SUITE image has no KiCad** -- `modal_suite/run_all_modal.py` builds
    `debian_slim` and has no switch -- so every pcbnew/wx test self-skips
    (exit 77) into its own bucket and is NOT a pass, and `tests/gui_parity/`
    is not collected by `run_all` at all. Those still need a local
    KiCad-python session (see the parity-gates list below).
    **This is the SUITE app only; do not generalise it to "the cloud".** The
    STRESS app carries KiCad BY DEFAULT since 2026-08-23:
    `cloud_replay_sets.py --with-kicad` (default true, `--no-kicad` opts out)
    switches `modal_sweep/modal_app.py` onto the image
    `cloud_replay_sets.DEFAULT_KICAD_IMAGE` names and PROVES both front-ends at
    build time (`import pcbnew` + `kicad-cli version`), so the oracle legs
    actually run; such a wave suffixes its label `-kc`, or `-kc-<tag>` when
    `KICAD_SWEEP_KICAD_IMAGE` picks another image, so two images never share an
    arm.
    **The two defaults differ, so name the entry point:** `modal_app.py` read
    on its own defaults `KICAD_SWEEP_WITH_KICAD` OFF, while
    `cloud_replay_sets.py` -- the CLI you actually launch -- defaults it ON.
    That recipe (`from_registry` + `USER root`, since the official image runs
    as USER kicad; + `python-is-python3`, since Modal's builder shells out to
    `python -m pip`; + `--break-system-packages` for PEP 668) is the proven
    way to give the suite image KiCad too, and would recover the
    KiCad-gated self-skips, among them `test_910_fill_for_delivery` and the two
    `test_1279_*_pcbnew` tests (each wants KiCad's bundled python), and the three whose pcbnew/wx half re-runs under
    KiCad's python and exits 77 without one -- `test_505_min_connection_clamp`,
    `test_505_gui_half_runs` and `test_engine_kwarg_parity_launch` -- plus
    `test_1449_inrun_edge_floor`, whose oracle leg wants kicad-cli.
    The env-level default is OFF because a new base image is
    a NEW BASELINE ERA that voids cross-wave numeric comparisons -- a reason
    that does NOT apply to the pass/fail suite, which compares no numbers
    across runs.
    **One other kind of `run_all` self-skip is NOT about KiCad at all**: the
    `test_622_*` tests that plan with CP-SAT skip without `ortools`. It is the
    bus step's dependency, listed in `requirements.txt` (#1355), so the suite
    image has it and runs them; a local Python without it still skips them.
    `tests/README.md` has more on both kinds.
  - The image is a clean checkout of HEAD, so it is reproducible and you can
    keep editing while it runs; `KICAD_SWEEP_DIRTY=1` ships the working tree
    instead and stamps the provenance `+dirty` (use it to run the suite over
    an uncommitted change).
  - **When a cloud run fails tests that pass locally, suspect the IMAGE before
    the code.** The first full run reported 15 such failures and not one was a
    code defect: a missing git INDEX (`corpus_boards()` asks `git ls-files`, so
    with no `.git` it returns `[]` and corpus tests grade an empty set instead
    of skipping), missing Pillow, missing pytest, and a Python version
    mismatch. The image now rebuilds the index by replaying the host's
    `git ls-files -z` list through `git add --force --pathspec-from-file`
    (never `git add -A`, which honours .gitignore and drops a
    tracked-before-the-rule board), installs `requirements.txt`, and matches
    the interpreter you launched with -- and it ASSERTS the board count against
    the host at build time, so a short corpus fails the build rather than
    quietly shrinking what the tests grade. See `tests/README.md` for the
    table.

## What a placement run is FOR (read before grading one)

**The objective is a board that ROUTES: parts arranged so they work together,
and zero `unrouted` and zero `broken` nets at the end. It is NOT restoring
parts to the poses they had before.**

So, when grading a placement:

- **Lead with the routed outcome** — `board_score`'s `blocking`
  (`unrouted`, `broken` and the rest, as one sum), then `joins_needed` (the joins
  the open nets still need: a missing 17-pad rail is 16, one stranded pad 1,
  where `blocking` counts each as one net), with `quality` (vias, copper_mm,
  segments) as the tie-break after that.
- **The human original is a BENCHMARK TO APPROACH, not a pose to match**
  (its vias / copper_mm / segments), because a human layout is one solution,
  not the only one.

**A part whose pad copper lies outside the outline is the top-priority
placement defect**, ahead of every clearance graze: its nets cannot be routed
at all, so it converts one-for-one into `unrouted` and `broken`. Measured, run
10: 11 such parts produced ALL 13 unrouted nets and most of the 37 broken ones.
Read WHICH parts off `render_placement --json-out`'s
`checklist.a_off_outline.pad_copper_gating`; its sibling `pad_copper` also
lists parts on the outline by design (a castellated module's half-holes, a
round pad whose bbox corner crosses), which do not gate. Since #1096 a gating
part makes `check_assembly` NOT BUILDABLE (per pad, margin 0, a lock does not
exempt it), because run 36 routed a board with C20 7.84 mm below its outline
on a `buildable` verdict; `oob_pad_copper_overrun_mm` is the distance, and
`oob_pad_copper_refs` carries a ranking magnitude, not a distance.

**Footprint GRAPHIC copper past the outline is the same defect (#962)**, and
it used to be invisible: a drawn tab or antenna is not a pad, and check_drc's
`immutable-graphic` waiver accepted any footprint graphic at the edge.
`place_pose set U2 115.34 93.6 --rot 90` put esp_prog U2's F.Cu tab 1.11 mm off
the board with place_pose `legal`, check_drc clean and check_assembly
buildable. It is now one measurement, `check_drc.footprint_graphic_outline_census`,
read by check_drc (`graphic-off-board`), by `grade_pad_legality`
(`oob_graphic_copper_*`, which place_pose gates on) and by
`render_placement`'s `checklist.a_off_outline.graphic_copper`. A LOCK is not
a waiver: placement stamps locks itself, so a lock would launder the overrun
the last lap made. Grazes INSIDE the outline stay accepted as library art,
but only `check_drc --baseline <the run's starting board>` can tell an
inherited graze from one a part move created (`graphic-board-edge`); without
it they read `unverified`. Pass `--baseline` whenever you have that board.

**Another part's pad ON that copper is the same blind spot (#1266).** Pad
legality measured pads against pads, so `place_pose set C3 135.6 96.69 --rot
180` parked esp_prog C3 on U2's tab -- one pad across its edge, one wholly
inside the filled shape -- `legal`, `buildable`, and check_drc saw only the
first. `check_drc.footprint_graphic_pad_census` is the one measurement:
check_drc grades the interior, `grade_pad_legality` publishes it as
`graphic_pad_*` (place_pose gates on it), the seat gate
(`LegalityContext.pair_shortfall`, which `place_simple`'s final legality
reads) charges it against pads with an off-board seed licensing nothing, and check_assembly gates a contact the way
it gates courtyards -- a member MOVED vs `--baseline`, report-only without
one -- because human boards ship such contacts by design (net ties on Kelvin
shunt pads, a jumper on an antenna feed; a tie's own net is never a stack).

**Judge a placement by routing it, over seeds.** `py_placer/place_simple.py`
gives the same placement for the same board, inputs and `--seed`, but seeds
differ more than most changes to its objective or inputs: on ch32v003_usb,
seeds 0-3 of one configuration routed 24-54 vias. So place several seeds of
each arm, route each by the board's recorded chain (blocking first, then
joins_needed, then vias, copper_mm, segments), and LOOK at the routed boards -- the objective's
own cost, crossings and hpwl are proxies for ranking unrouted candidates,
never the verdict.

## Stress testing & A/B replay

Every recorded stress run leaves a `redo_commands.sh` manifest that replays the
full chain with **no LLM**. To regression-test or A/B an engine change across the
board corpus, use `tests/stress/ab_replay_grade.py` (whole-set replay + DRC/
connectivity grading) or `tests/stress/redo_diff_stage.py` (diff-pair stages only).
For CORPUS-SCALE work (~$1/arm on rented cores, keeps the routed boards):
`tests/stress/cloud_replay_sets.py` A/Bs a change over whole sets, and
`tests/stress/corpus_bisect.sh` scores one engine commit for bisecting a
regression. See `tests/stress/RUNBOOK.md` ("Replaying & A/B (no LLM)" and
"Corpus-scale A/B and bisect on the cloud") for the recipes and the rules that
make them trustworthy -- notably: the baseline is the RECORDED RUNS re-graded
(not an archived wave), grade both sides on the same terms, compare only boards
that replayed an IDENTICAL chain, and **a two-board result is not a default
change** (per-board spread is +-2..3 nets).
The corpus itself is not redistributed: anyone builds it with
`tests/stress/build_corpus.py`, from each set's pinned manifest and the
recorded chains in `tests/stress/corpus_chains/` (RUNBOOK, "Building the
corpus yourself").
**Arc outlines barely run in the replays of the sets before set35**: their prep rebuilt Edge.Cuts
as chained lines, so a change to how an arc outline is read needs boards of its
own.
**Per-net via sizes (#530) never run in those replays**: they are live only when
route.py is given no `--via-size`, and 396 of the 403 recorded route steps pass
one. A change that touches per-net vias is A/B'd with
`tests/stress/pernet_via_ab.py`, which replays each board's recorded route step
with `--via-size` stripped (176 boards qualify).

**A new PLACEMENT objective term ships on by the routed result.** Route both
arms over the same seeds on representative boards (the rule above), compare
paired per board and seed, and keep the arm that routes better on most of
them and worse on none by more than the seed spread. A term that only lowers
the objective it is part of has shown nothing.

## Keep CLI and GUI routing in sync

There are two front-ends to the same routing engine, and a fix to one is
**not** automatically a fix to the other:

- **CLI scripts** — `route.py`, `route_diff.py`, `route_planes.py`,
  `repair_planes.py` (renamed from `route_disconnected_planes.py`; the CLI
  remains a standalone utility only — the chain step is absorbed into
  route.py's finalize, #562), `bga_fanout.py`, etc. Their `main()`
  parses args and calls the shared engine functions (`batch_route`,
  `batch_route_diff_pairs`, `create_plane`, `generate_bga_fanout`, ...).
- **GUI plugin** — `kicad_routing_plugin/` (`swig_gui.py`,
  `differential_gui.py`, `planes_gui.py`, `fanout_gui.py`) calls those
  **same shared functions directly** (with `return_results=True`,
  `dry_run=True`/`output_file=""`), building `PCBData` from the live
  pcbnew board via `build_pcb_data_from_board` rather than parsing a file.

Because both call the shared engine, fixes **inside** those functions are
picked up by both for free. The gaps appear at the edges:

- **A fix in a CLI `main()` only** (argparse, defaults, output writing,
  post-processing) is invisible to the GUI — the GUI re-implements that
  layer. Put shared logic in the engine function, not in `main()`.
- **A new engine parameter / flag** must be threaded through *both* the
  argparse layer *and* every GUI call site (plus its config dict, the
  options panel, and `settings_persistence.py`). A new `batch_route`
  kwarg that only `route.py` passes silently does nothing in the GUI.
  It must also stay **Claude-settable end to end**: (1) the GUI plan
  executor (`ai_plan.py`) applies any snake_case param whose name
  matches a dialog control — so name the control after the param and add
  it to `reset_params_to_defaults` (the plan executor resets through
  that, or the param leaks between steps); (2) add the `--flag` →
  param-name mapping to `tests/stress/manifest_to_plan.py` `FLAG_PARAMS`
  so recorded manifests convert to `*_plan.json` with the param intact.
  Verify with: convert a manifest carrying the flag and check the plan
  JSON step params include it. (There is **no longer a third step**: the
  GUI-parity gates used to hand-mirror a config map in
  `test_gui_engine_parity.py`, which had to be kept in sync by hand and
  silently drifted. Both gates now drive the REAL dialog through a plan,
  so a new param needs no mirroring — if it reaches the dialog control it
  reaches the engine.)
- **A changed default** must match in both places — the GUI sets its own
  values from UI controls and does not inherit argparse defaults.
- **Parser/obstacle/writer fixes** in shared low-level modules are used by
  both, *except* file-text-parsing fixes in `parse_kicad_pcb`: the GUI
  builds `PCBData` from pcbnew instead, so `build_pcb_data_from_board`
  must be kept at parity with the text parser separately.

- **A post-pass added to a CLI `main()`** (running *after* the shared engine
  call — cleanup, oracle recheck, DRC-floor writeback) is invisible to the
  GUI unless separately replicated (the set11 plane-shorts bug:
  `repair_planes.main()` (then `route_disconnected_planes`) ran
  `clean_plane_copper`, the planes tab didn't). Prefer putting the pass INSIDE the shared engine function; when it
  must operate on the written file, refactor a **board-level core** and call
  it from both fronts (as `compute_plane_copper_cleanup` now backs both
  `clean_plane_copper` and `planes_gui._run_plane_copper_cleanup`).

**Rule of thumb:** whenever you change routing behavior via the CLI, check
whether the corresponding GUI call site (and its options panel) needs the
same change — and vice versa. When adding a flag, grep the
`kicad_routing_plugin/` call sites for the function you changed and wire it
through there too.

**Parity gates (run these when touching CLI/GUI routing):**
- **All of them at once: `python3 tests/gui_parity/run_gui_parity.py`**
  (`--filter 1698 666` for some). `run_all.py` never collects
  `tests/gui_parity/` and the suite image has no KiCad, so this sweep is the
  only thing that runs these gates: one went stale on main unseen until a sync
  ran it. One gate at a time, each killed with its process group past
  `--timeout`; exit 77 is listed apart as a declared SKIP, never a pass.
- `tests/gui_parity/test_714_mirror_pcbnew_parity.py` — needs KiCad python; the
  acceptance gate for the placement writer's **layer flip**. Compares the
  footprint block `write_placed_output` emits for a side change against the
  block pcbnew writes after `FOOTPRINT.Flip(pos, FLIP_DIRECTION_TOP_BOTTOM)` +
  `SaveBoard()`, as canonical trees: numbers to integer nanometres (so the
  tolerance is exactly zero, not a float epsilon), `at` angles folded, children
  sorted, and the uuid multiset asserted rather than normalised away. **Exits 2
  when pcbnew is absent and does NOT self-skip**: it is the flip's acceptance
  gate, and a gate that exits 0 without running reads as a pass. Run it
  whenever you touch `placement/writer.py`'s flip
  path or `kicad_parser.flip_layer_token`; ~2 min. Its wx-free siblings are
  `tests/test_714_{mirror_discriminates,side_self_consistency,flip_roundtrip,
  refusals,identity_write_unchanged}.py`, which `run_all.py` does collect.
- `tests/gui_parity/test_manifest_plan_parity.py` — no wx; asserts every CLI
  `--flag` survives `manifest_to_plan` into the GUI plan step (plan→params).
- `tests/gui_parity/test_cli_postpass_coverage.py` — no wx; asserts every CLI
  `main()` post-engine pass has a GUI counterpart, and blocks a new CLI-only
  post-pass (Class-2 drift). Register new passes there.
- `tests/gui_parity/test_settings_roundtrip.py` — needs KiCad python; builds
  the REAL headless dialog and round-trips the settings dict: save (the CLOSE
  path), restore (the reopen path), restore from a LEGACY dict whose keys a
  newer version dropped, re-save key parity, and one VALUE round trip (a
  non-current Escalation choice must come back in a fresh dialog -- key
  parity cannot see a value restore silently drops). **Run it whenever you add,
  rename, or REMOVE a dialog control** — deleting one without updating
  `settings_persistence` crashes on close and loses the user's settings
  (that shipped once; see 31f359c). Seconds to run, no routing.
- `tests/gui_parity/test_fanout_rotated_gui.py` — needs KiCad python; the first
  gate that ran a **fanout** step (the other fanout gates are indexed in
  `tests/gui_parity/README.md`). Drives the REAL FanoutTab on a rotated
  QFN (haasoscope U2, QFN-76 @ 90°) and compares against the CLI's text-parsed
  engine call, replaying the tab's OWN captured kwargs so the two fronts cannot
  differ by a parameter. Asserts side classification parity (the check that
  catches a local-frame bug), emitted-copper parity, and outward escapes.
  Seconds to run. Its wx-free half is `tests/test_rotated_footprint_frame.py`
  (round-trip invariants + change detectors, ~1 s, runs under `run_all.py`).
  **Fanout is the only routing consumer of `pad.local_x/local_y`**, and those
  are the one PCBData field the GUI COMPUTES rather than reads — the gate's own
  docstring and fix commit 301ee1b3 record the `_global_to_local` bug that
  motivated these.
- `tests/gui_parity/test_fanout_backside_gui.py` — needs KiCad python; the
  same shape for a **flipped BGA** (bus622-take5's `flip_frame`, which
  re-derives every pad's locals when it turns the board over). Builds its own
  fixture -- glasgow's U30 flipped to B.Cu through pcbnew's `FOOTPRINT.Flip`,
  saved to a temp dir with its `.kicad_pro` -- drives the REAL FanoutTab,
  replays the tab's kwargs through the text-parsed engine, and asserts the
  mirror frame was TAKEN on both fronts (a spy on `to_front_frame`, the
  change detector), identical tracks/vias/failed nets, and every surface
  escape on the part's own face. Under a minute.
- `tests/gui_parity/test_gnd_vias_gui.py` — needs KiCad python; the only gate
  that runs the Planes tab's **Add GND vias** step. Real PlanesTab, real
  create_plane, against `route_planes.py --add-gnd-vias` on the same files:
  class clearance, `.kicad_dru` layer rules, every copper layer and the fab
  edge floor, and identical via positions on both fronts, with GND on two
  layers (on one, #1667: no via on either front, and both say why). Seconds to
  run.
- **A gate that waits on a tab's worker must run a real MainLoop**
  (`tests/gui_parity/wx_pump.run_until`), never a `wx.YieldIfNeeded()` loop:
  the tabs collect results through `wx.CallLater`, and Yield-pumping never
  fires wx timers on Windows -- the fanout gates sat out 16-35 min budgets
  there and graded empty results while the worker had finished in 0.5 s.
- `tests/gui_parity/test_gui_engine_parity.py` — needs KiCad python; runs the
  plan through the GUI engine path and grades the two final boards against
  each other. The key-by-key diff of the full batch_route param set is a
  separate tool, `tests/gui_parity/diff_engine_kwargs.py`, over two
  `KICAD_DUMP_BATCH_KWARGS` captures.

  **How to run it (it is NOT a special-session thing — just run it):**

  ```bash
  python3 tests/gui_parity/test_gui_engine_parity.py            # default board
  python3 tests/gui_parity/test_gui_engine_parity.py [board.kicad_pcb] [--workdir DIR]
  ```

  It **re-execs into KiCad's bundled python automatically** (it probes
  `$KICAD_PYTHON`, then the running interpreter, then the platform's KiCad
  install -- the macOS app or a versioned Windows install on any drive -- and
  `/usr/bin/python3` last; `py_router/kicad_locate.py`), so plain `python3` is the correct way to launch it — you do
  NOT need to find the interpreter yourself. The dialog is constructed HEADLESS
  (`parent=None`, never shown, `WXSUPPRESS_SIZER_FLAGS_CHECK=1`), so no window
  appears and no display setup is needed. It routes the small in-repo board
  `kicad_files/splitflap_driver.kicad_pcb` (~9 s of chain), so it costs a couple
  of minutes, not an afternoon.

  Verify the prerequisites in one line before concluding you can't run it:

  ```bash
  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
      -c "import pcbnew, wx; print(pcbnew.GetBuildVersion(), wx.version())"
  ```

  **Do not skip this gate on the assumption that "this session has no wx/pcbnew"**
  — six consecutive `.gui-parity-checked` markers carried it over as "pending a
  KiCad-python session" while the prerequisites were installed and working the
  whole time. CHECK with the line above; only record it as not-run if that
  actually fails.

  **macOS: if a wx gate hangs at ~0 CPU, it is NOT wx, load, or a deadlock — it
  is a modal alert you cannot see.** After a wx process is killed (a `pkill`, a
  timeout, a crash), macOS decides the app "quit unexpectedly" and the NEXT
  headless launch stops inside `NSApplication` bootstrap showing the
  *restore-windows* alert: `-[NSPersistentUIRestorer
  promptToIgnorePersistentState]` → `-[NSAlert runModal]`. Headless, nobody can
  click it, so it waits forever — the process sits in state `SN` accruing ~0.3 s
  of CPU over many minutes, which reads exactly like a hang. Diagnose it with:

  ```bash
  sample <pid> 3 -mayDie | grep -E "NSAlert|PersistentUI"
  ```

  The fix is a one-time user default (a sandboxed `HOME` does **not** work —
  `cfprefsd` serves the pref per-user regardless of `HOME`):

  ```bash
  defaults write -g ApplePersistenceIgnoreState -bool YES
  ```

  This cost an entire session's worth of "wx is blocked, gate not run" marker
  entries. With it set, `test_gui_engine_parity.py` completes in ~90 s.

  **The other invisible modal is wx's own log box.** A logged wx error opens it
  from the next idle event or at exit (`sample`: `wxLogGui::Flush` ->
  `wxDialog::ShowModal`, no NSAlert). So every headless `wx.App` is followed at
  once by `wx.Log.SetActiveTarget(wx.LogStderr())`, which
  `tests/gui_parity/test_wx_log_no_modal.py` enforces.

  **A hang with NO modal at all: `ExitMainLoop()` inside a nested `wx.Yield`.**
  `sample` shows the main thread idle in `MainLoop`, no worker thread left.
  Called while the UI thread is in a Yield (a tab's progress pump, the
  dialog's per-net connectivity check), `app.ExitMainLoop()` stops the Yield's
  run of the platform loop on macOS, not the MainLoop's, which then waits
  forever. It is a timing race (a gate hung 3 runs in 25). End a headless loop
  with `headless_plan.exit_main_loop(app)`, which waits until the loop is not
  yielding; `run_plan` and `wx_pump.run_until` already do.

  Two caveats when reading its output:
  - It **REPORTS divergence; it is not pass/fail.** Known-deliberate divergences
    exist (the CLI mains' kicad-oracle recheck, `clean_plane_copper`, end-of-run
    reconciliation, `.kicad_pro` floor carryover, the plan-parameter whitelist),
    so read the printed diff rather than trusting an exit code.
  - Its plan is a **signal + plane** chain, so it does NOT exercise diff-pair or
    impedance/coplanar parameters. A gap on those (e.g. the `coplanar_gap` one
    fixed in `c99ffb4`) can pass this gate untouched — cover such params with a
    diff-pair board and `check_impedance.py`.

  Siblings worth running the same way: `test_gui_livechain_rp2350.py`
  (reshaped to the #562 chain — pour → ONE route step carrying the plane
  nets in its `--nets`, whose in-run finalize is the weld/repair/oracle;
  both legs stage-aligned again and PASS. Two teachings baked into it: the
  plane nets must ride in the route step's net list or the finalize excludes
  the pours BY PLAN, and it stages its project-less fixture with a
  pcbnew-authored `.kicad_pro` — a project-less board makes the two fronts
  legitimately diverge), and
  `replay_plan_vs_run.py` — the latter is the *general* harness (a real headless
  `RoutingDialog` + real `PlanExecutor`, nothing mocked; it caught #493's
  one-ULP netclass clearance bug on its first run). See
  `tests/gui_parity/README.md`.

**Tracking the last-audited commit:** `.gui-parity-checked` (repo root,
git-committed) holds the SHA of the last commit a full CLI/GUI parity audit
covered, plus the date and outcome. To bring it up to date: `git log
--oneline <that-sha>..HEAD` to see what's new, `git diff <that-sha>..HEAD --
<CLI scripts> kicad_routing_plugin/` to see the engine-side vs GUI-side
diffs, then check every new engine parameter/flag/results-data key against
the GUI call sites (per the rule of thumb above). When the audit finds and
fixes a gap, commit the fix first, note it in the file, then update the file
to current `HEAD` and commit that too — so the recorded SHA always reflects
"parity confirmed as of here," not "parity assumed."

## KiCad Parser Usage

Full user-facing API docs (parser, writer, modification, config, net
analysis, impedance) live in `docs/python-api.md` and the `docs/api-*.md`
pages — keep them in sync when changing these modules. The doc examples are
verified by `tests/run_doc_examples.py`. Quick reference:

The project uses `kicad_parser` module to parse KiCad PCB files:

```python
import sys
sys.path.insert(0, "py_router")
from kicad_parser import parse_kicad_pcb, Pad, Footprint, PCBData

pcb = parse_kicad_pcb('path/to/file.kicad_pcb')
```

### PCBData Structure

- `pcb.footprints` - Dict[str, Footprint] keyed by reference (e.g., 'U9', 'R1').
  **Every footprint BLOCK is an entry (#726)**: when two blocks claim one
  reference the first keeps the bare name and later ones get a file-order
  ordinal (`TP4`, `TP4~2`), so `len(pcb.footprints)` is the block count. A
  reference-LESS block is keyed `#<uuid>`. `pcb.duplicate_references`
  ({reference as the FILE spells it: occurrence count}) is how a consumer
  reports the board's own spelling back to a human. Both parse paths derive
  the keys with the same `disambiguate_references` over their own ordered
  footprint list, so they agree. **Writers must resolve blocks through
  `iter_footprint_blocks`**, never by matching the Reference string: one
  placement used to rewrite every block carrying the name.
- `pcb.nets` - Dict[int, Net] keyed by net_id
- `pcb.segments` - List of track segments
- `pcb.vias` - List of vias
- `pcb.board_info` - BoardInfo (layers, bounds, stackup)

### BoardInfo / Stackup Attributes

- `pcb.board_info.copper_layers` - List[str] of copper layer names (e.g., ['F.Cu', 'B.Cu'])
- `pcb.board_info.layers` - Dict[int, str] layer_id -> layer_name
- `pcb.board_info.board_bounds` - (min_x, min_y, max_x, max_y) or None. Copper
  and poses are laid out from it, so it keeps its coarser reading of an arc
  (`BOUNDS_CHORD_EPS`, #1700) and a ring can stand up to 5 um past it
- `pcb.board_info.board_thickness` - mm a through via is drilled through: the
  stackup summed, else `(general (thickness ...))`, else None (#502; never a
  1.6 default). More than 10% past the thickness a rung's drill is legal at
  (1.76 mm for the stock rungs: a fab holds thickness to +-10%) `fab_tiers`
  raises that drill to thickness / ratio (8:1 standard, 10.67:1 advanced);
  past 3.2 mm, the thickest standard board, the declaration is taken for an
  unset stackup and nothing is raised, with a warning
- `pcb.board_info.stackup` - List[StackupLayer], ordered top to bottom
  (NOT `pcb.stackup`). Empty list if the board has no stackup section.
- StackupLayer fields: `name`, `layer_type` ('copper', 'core', 'prepreg', ...),
  `thickness` (mm), `epsilon_r`, `loss_tangent`, `material`. A multi-sheet
  dielectric (`addsublayer`) is ONE entry whose values combine every sheet
  (#1222; the rule is in `docs/api-kicad-parser.md`) -- never re-read the
  first `(thickness ...)` of a layer block yourself
- `pcb.board_info.pad_to_paste_clearance` / `_ratio` - the board's paste
  margin, the last term of a pad's paste-margin resolution (#962)
- `pcb.board_info.via_protection_setup` - the board's via protection policy,
  all five tokens, from either setup form; an undeclared token takes KiCad's
  factory value. What a via is FABRICATED with is
  `fab_notes.effective_via_protection(via.tenting_attrs, setup)`, token by
  token (#962)
- `pcb.paste_apertures` - every solder-paste OPENING (#962): pad openings
  grown by their resolved margin, paste-only pads, and paste-layer graphics
  (esp_prog U2's F.Paste tab around an F.Cu-only pad). Which nets an opening
  concerns is `paste_apertures.apertures_for_net` -- a graphic opening belongs
  to the owner's copper it overlaps, SMD or through-hole. A declared pad
  rectangle is NOT its paste opening; anything asking "is this via under
  solder" must read these

### Footprint Attributes

- `footprint.reference` - Component reference (e.g., 'U9')
- `footprint.footprint_name` - Footprint library name (e.g., 'interf_u:PGA120')
- `footprint.pads` - List[Pad] of pads
- `footprint.x`, `footprint.y` - Footprint position
- `footprint.rotation` - Rotation in degrees
- `footprint.layer` - Layer (e.g., 'F.Cu')
- `footprint.net_tie_groups` - List[List[str]] of pad-number groups the
  footprint deliberately shorts (`(net_tie_pad_groups "1, 2")`, Kelvin shunts /
  net-ties). KiCad's clearance exemption between the grouped pads is LOCAL:
  the tied net's copper may contact the partner pad only where the contact
  lies on its own pad. Consumers: `PCBData.net_tie_exempt_pad_ids(net_id)`,
  the obstacle builders (own-pad-sliver lift), and check_drc's waiver --
  which KiCad applies at a partner that is not a plain rect only when the
  track's uuid sorts before the partner pad's (#1737, measured; check_drc
  follows it, and names a contact the footprint forces as `net-tie-order`). The
  tracks and vias a run lays at such a pad get uuids that do
  (`net_tie_order.put_first`; on the live board `gui_utils.order_net_ties`).
- `footprint.owns_edge_cuts` / `footprint.owns_board_outline` - #829. The
  first is the FACT (this footprint draws Edge.Cuts of its own, so its
  `(at x y rot)` transforms part of the outline); the second is the DECISION
  (that geometry is the BOARD's boundary rather than a relief the part
  carries). A footprint is CARRIED -- `owns_board_outline` False, still
  movable -- only when its segments **close on themselves** (a window, slot or
  milled relief) AND either the footprint has pads and the shape **encloses
  none of them**, judged in the footprint's own frame (#1409), or that shape
  lies inside the outline the board draws without it. An open path cannot be a
  cut-out, so it is always boundary. The pad test is the one that does not
  flip with a move: containment is judged at the part's CURRENT pose, so on
  its own a carried window read structural once its part was off the board,
  and on a pile `place_pose set` could never bring the part back. It reads
  which side of the ring the part's copper is on -- a hole beside or under a
  part leaves its pads outside the ring, a ring that IS the board's edge has
  them inside (a castellated pad ON the ring counts as inside). A bounding box
  of pads and courtyard does NOT separate the two: a reverse-mount LED window
  stands further past its part's pads and courtyard than a module's drawn
  board outline stands past its own pads. A ring around one of the part's own
  pads (a plated slot) and a pad-less footprint's ring are left to
  containment, as before.
  **Anything that MOVES a footprint gates on `owns_board_outline`, never on
  `owns_edge_cuts`** -- a relief parented to a part travels WITH it by the
  designer's intent (crkbd draws 184 per-LED windows that way; #628 measured
  that freezing such a part costs it every legal pose it has), and must stay
  movable. Deciding on containment ALONE was wrong three measured ways: a
  connector drawing the real board's edge on a PANELISED board sits inside the
  panel frame; `extract_board_contours` short-circuits a 4-segment axis-aligned
  rectangle to no rings, so the same geometry classified differently depending
  on how the outline was spelled; and a round window's bounding-box CORNER
  escapes a round board while the circle does not. Both parse paths fill these,
  sharing one decision function (`kicad_parser.classify_outline_owners`).
- **A footprint's own COPPER is copper (#908).** `fp_poly`/`fp_line`/`fp_arc`/
  `fp_rect`/`fp_circle` on `F.Cu`/`B.Cu` inside a footprint block — a SOT89
  tab, a PCB antenna, a solder-jumper bridge — parse as net-0
  `Segment(graphic=True, owner_ref=<footprint key>)`, exactly like #337's
  board-level `gr_*`, in BOTH parse paths. A footprint shape cannot carry a
  `(net ...)` in KiCad, so #337's "net-tied is functional, net-less is a logo"
  guard cannot split them: **`footprint_copper_is_functional(pad_count)` does,
  and the writer's silkscreen mover reads the same predicate** — a footprint
  with copper pads owns a land pattern (modelled, and NOT relocated to silk any
  more; it used to be, on every write, on both fronts), a pad-less one is a
  logo (relocated from the two outer layers, as #146 has always done, and therefore
  not modelled there; on an inner layer it stays, and is modelled). NPTH
  pads do not count. The perimeter is the segments; a FILLED shape's interior
  (`segment.graphic_ring`, #1181) is stamped by the obstacle map and graded by
  check_drc (against the hole of its own part's pad as an accepted
  `own-part-hole` row, a pair no pose can create or remove), lifted only for
  the shape's one own-pad net (or a declared tie
  group), and a touching track or via grants net-tie copper its net but no
  other footprint's (KiCad gives that copper none). A generator that does not
  route on the map asks `check_drc.FilledCopperGate` (`filled_graphic_refusal`
  for a few vias) rather than measuring to the strokes, and `BoardEdgeGate` for
  the outline and cut-outs (#1677, #1682, #1683): the fanout engines, the
  layer-switch and swap vias, the GND vias. A PAD grants a part's
  copper its net only when it is that part's own pad (#1266): a foreign pad
  over one vertex of esp_prog U2's tab used to waive its own short. #962 adds what a
  MEASUREMENT needs: `segment.drawn_width`
  (the stroke as drawn -- `width` models a stroke-0 fill at the track width),
  `graphic_kind`, `graphic_circle` (the true circle; the outline is an inscribed polygon)
  and `graphic_filled`, and `pcb.graphic_copper_unmeasured` names the copper
  the parser skips (logos, bezier curves, copper text) so a grade can say what
  it did not see. The own-pad lift below does NOT make that copper free to
  put vias in: its paste opening is `pcb.paste_apertures`.
  **The obstacle map's own-pad lift is the half that is not free**: net-0
  copper is foreign to every net including the pad it was drawn around, so
  `check_drc.graphic_own_pad_nets` lifts the graphic segments that touch a pad
  of their OWN footprint, per SEGMENT — never the whole cluster, or a GND route
  would cross watchy's whole antenna. The two-net test is per SHAPE: a drawn
  shape (one uuid) whose pieces touch pads of two nets with no declared tie
  is lifted for neither, and check_drc grades a track or via beside it as
  KiCad does (`graphic_bridges`) -- no one edge of a part body drawn between
  its two pads touches both, so a per-segment test lifted every edge. A pad
  such a shape COVERS (a printed antenna's feed pad) is reached only through
  it, and KiCad reports every connection to it: its pieces along that pad are
  lifted for the pad's net alone, the pad's edges inside the shape are held
  (`forced_pad_windows`, `forced_window_edges`), and check_drc accepts a
  landing clear of the rest of the shape as a counted `forced-contact` row,
  which the route step discloses (`forced_contacts`). It is a subset of
  `graphic_effective_nets(include_mutable=False)` (attrs + pads), which is a
  subset of the checker's `include_mutable=True` answer, so **the generator can
  never be more permissive than the checker**; do not "simplify" it onto the
  full answer.
  **A step that LAYS copper reads `check_drc.graphic_open_nets`**, which closes
  a shape to its own pad's net as well wherever each pad it touches is reached
  beside it: KiCad names every track and via on such copper, that net's too. It
  stays open where the shape covers its pad, on a declared net tie, and for a
  gap's last question (`mask_openings.lifted`), so no net stays open for it.
  The graders read `graphic_own_pad_nets`.
- `footprint.ref_label` - Optional[RefLabel]: the Reference silkscreen text's
  geometry (#481): `at_x/at_y` (footprint-LOCAL mm), `rotation` (the stored
  angle, which is ABSOLUTE board angle — probed on KiCad 10, `% 360`
  normalized), `size_h/size_w`, `thickness`, `layer`, `justify` (raw tokens;
  `mirror` is meaningful on B-side), `hidden`, `is_property_node` (False =
  KiCad 6/7 `fp_text` form). Both parse paths fill it identically
  (`tests/gui_parity/test_ref_label_pcbnew_parity.py` pins that). Consumers:
  `placement/labels.py` (beautify_labels engine), `write_label_output`.

### Pad Attributes

- `pad.pad_number` - Pad identifier (e.g., 'H2', '1')
- `pad.net_id` - Net ID (int)
- `pad.net_name` - Net name (e.g., '/PC-A7')
- `pad.global_x`, `pad.global_y` - Absolute position
- `pad.local_x`, `pad.local_y` - Position relative to footprint
- `pad.size_x`, `pad.size_y` - Pad dimensions in board space (resolved from the
  pad's absolute angle; swapped for ~90° pads so they're axis-aligned)
- `pad.rect_rotation` - Residual rect tilt (deg, in (-90,90]); 0 for axis-aligned
  pads, non-zero only for pads on non-orthogonal angles. Obstacle/DRC geometry
  rotates the pad rectangle by this. Run `check_pads.py` before fanout to catch
  mis-modelled (overlapping) pad geometry.
- `pad.shape` - 'circle', 'oval', 'rect', etc.
- `pad.layers` - List of layer names
- `pad.drill` - Drill diameter (0 for SMD, >0 for through-hole)
- `pad.hole_x`, `pad.hole_y` - Drill/hole position when the pad copper is
  OFFSET from it (`(drill (offset x y))`, castellated-module paddles);
  `None` = hole at `global_x/global_y`. `global_x/global_y` is always the
  COPPER center (clearance/DRC/obstacle consumers use it directly); drill
  geometry must use `pad_drill_capsule`/`pad_drill_circles` or hole_x/y.
- `pad.pad_type` - 'smd', 'thru_hole', 'np_thru_hole', 'connect'. NPTH pads have
  NO copper even when `layers` lists `*.Cu` (size = mask opening only): skip them
  in copper-clearance logic, only their drill hole matters. For "does this pad's
  barrel tie copper layers together", use `pad_is_plated_through(pad)` — never
  bare `pad.drill > 0` (a net-tied NPTH mounting hole is not a connection, #328)
- `pad.component_ref` - Parent component reference
- `pad.pinfunction`, `pad.pintype` - Pin metadata
- `pad.castellated` - KiCad `(property pad_prop_castellated)`: a deliberate
  half-hole pad ON the outline (both parse paths). The routing mains' retract
  post-pass (`pcb_modification.retract_castellated_landings`) pulls track ends
  landing in its edge-clearance zone back to the pad's inner reach, and those in
  any other pad near the outline back to where they stand clear of the zone.
- `pad.local_clearance` - RESOLVED per-pad clearance override in mm (#326): the
  pad's own `(clearance ...)`, else the footprint-level override (recorded raw
  in `footprint.clearance`), else 0 (= global/netclass clearance applies).
  KiCad enforces max(the two items' clearances) per pair; the obstacle stamps
  and check_drc honor it the same way. Clearance consumers should read this
  field, never re-derive footprint inheritance.
  **The PLACEMENT side honors it too, since #697** — `placement.legality`'s
  `PadClearanceModel` resolves each pad pair at check_drc's own value
  (`max(clearance, netclass a, netclass b)` → `.kicad_dru` layer rules over the
  SHARED copper layers, which REPLACE → `max(…, lc_a, lc_b)`), and CALLS
  check_drc's `pad_copper_layers` / `pads_shared_layer_clearance` rather than
  mirroring them. It is strictly inert (`model.active` False, every consumer on
  its original flat-scalar path) when the board declares no netclass, no dru
  rule and no pad override. Before #697 the census priced every pair at one
  flat scalar and read `local_clearance` nowhere in `py_placer/`, so a board
  failing DRC on a 1.016mm fiducial keep-clear reported **0 conflict pairs** to
  fix. Two consequences worth knowing: a pair graded above the board-wide
  clearance is disclosed in `grade_pad_legality`'s `required` key (print it via
  `legality.format_required_clause`, never a hand-copied string), and
  `placement/fanout_clearance.py` prices its pairs through the same model
  (#725).
- `pad.mask_reach` - RESOLVED reach of the pad's solder-mask opening past its
  copper in mm (its own mask margin, else its footprint's, else the board's,
  plus the project's `solder_mask_to_copper_clearance`; 0 where nothing opens),
  both parse paths. Another net's track or via nearer than that, on the outer
  layer the opening is on, is KiCad's `solder_mask_bridge`. **Every step that
  lays copper keeps the larger of it and the pad's clearance**: read it where
  you read `local_clearance`, through `mask_openings.pad_asks(pad, layer)` (or
  `config.pad_override_clearance(..., layer=)`, `pad_pair_clearance`), never by
  raising `local_clearance` -- two pads do not keep it from each other, and
  check_drc grades clearance by that field. No net stays open for it: the
  rescue's last question is asked with the openings `lifted`, and the run names
  the nets (`mask_openings` in `--json-out`); check_drc counts them apart
  (`mask-opening`), and a via in the opening of a pad of its OWN net too
  (`via-beside-own-pad`, `mask_openings.own_rows`), which no step keeps out.
  The other openings are kept the same way, each for the nets
  whose pads stand in it: a shape drawn on a mask layer and the ring round a
  bare hole (`mask_artwork.DrawnOpening`, `net_keepouts.derive_mask_openings`),
  and the opening round every via where the board's setup leaves its vias
  uncovered.
- `pad.zone_connection` - RESOLVED zone-connection override ('none', 'thermal',
  'solid', 'thru_hole_only'; None = the zone decides): the pad's own
  `(zone_connect N)`, else its footprint's, both parse paths. Ask
  `kicad_parser.pad_joins_zone(pad, zone)` / `pad_zone_connection(pad, zone)`,
  never the raw field: a pad a zone does not join (NONE) gets no pour credit in
  `check_net_connectivity` and is knocked out of the fill model at the zone's
  clearance, so it needs its own track (a GND solder-jumper half with
  `(zone_connect 0)` shipped open while every grade credited the pour).

### Through-Hole vs SMD Pads

- Through-hole pads (`pad.drill > 0`) block tracks on ALL layers
- SMD pads (`pad.drill == 0`) only block their specific layer
- Even unconnected through-hole pads (net_id=0) physically block tracks

### Net Attributes

- `net.net_id` - Net ID (int)
- `net.name` - Net name string
- `net.pads` - List[Pad] of connected pads

### Segment (Track) Attributes

- `segment.start_x`, `segment.start_y` - Start point
- `segment.end_x`, `segment.end_y` - End point
- `segment.width` - Track width
- `segment.layer` - Layer name
- `segment.net_id` - Net ID
- `segment.locked` - KiCad `(locked yes)`: user-pinned copper; its net is never
  rip-eligible (#521), no override
- `segment.held_by` - the `sense:<REF>.<PAD>` KiCad group holding this copper
  immutable (#1279, a declared Kelvin sense branch). A pass that moves,
  rewrites or removes existing copper must test
  `kicad_parser.is_immutable_copper(item)` (locked OR held), never `locked`
  alone; the hold is never written as `(locked yes)` and does not make the
  net's routes of the run unrippable

### Via Attributes

- `via.x`, `via.y` - Position
- `via.size` - Via outer diameter
- `via.drill` - Drill diameter
- `via.layers` - Layer pair as written. Whether the via spans only part of the
  stack is `via.via_type` (`through`/`blind`/`buried`/`micro`); read a via's
  copper through `geometry_utils.via_on_layer` / `via_copper_layers`, never off
  this pair
- `via.net_id` - Net ID
- `via.locked` - KiCad `(locked yes)` (see `segment.locked`)
- `via.held_by` - the `sense:` group holding this via immutable (see `segment.held_by`)
- `via.tenting_attrs` - Protection spec `{token: raw inner s-expr}` for
  `tenting`/`covering`/`plugging`/`capping`/`filling` (#489 §8); `{}` = the board
  specified nothing. Read by BOTH parse paths in the same normalized form. Pass it
  back via `generate_via_sexpr(..., tenting_attrs=...)` for any via that already
  existed — a RE-PLACED via (rip-up, sub-grid nudge, tap relocation) otherwise
  loses its spec and ships inheriting the board's setup instead, which is wrong
  for via-in-pad (needs IPC-4761 Type VII filled+capped+plated). Vias the tool ADDS
  emit **no protection token at all**, so they inherit the board's own
  `(setup ...)` policy — what pcbnew does for a via the GUI adds and KiCad for
  one the user places. **The one exception (#962):** a via under solder -- its
  barrel overlaps a same-net SMD pad or a paste opening of its own net --
  DECLARES Type VII, `(capping yes) (filling yes)`
  (`fab_notes.via_protection_stamps`), at ship time, when THIS run created
  the site: it added the via, or a part it moved put a pad or paste opening on
  an input via (`site_created`; place_fanout_clearance pulls cap pads onto
  same-net vias by design). Not stamped: a via the input already had under
  solder (kept as it was -- and given the input's spec BACK if it was stripped
  and laid again), a via whose spec DECIDES capping or filling (a tenting-only
  spec gets Type VII merged in), a board whose setup already says
  filled+capped, and a board whose FILE FORMAT predates the tokens (KiCad
  9.0's parser has no case for them, read from its source, not probed; those
  count `unstampable`). The record is `via_in_pad` in the route step's merged
  `--json-out`, and `check_drc` reports what still ships unprotected as
  `via-in-paste` (`--baseline` accepts only a via the input had under solder,
  unprotected; on a pre-KiCad-10 file every other such via is accepted
  `undeclarable-via-in-paste` and counted, since the file cannot declare it).
  Probed against pcbnew 10.0.0: a via at
  `*_MODE_FROM_BOARD` serialises with NO token and a token appears **only** for
  an explicit override, so anything stamped turns an inheriting via into an
  override. The old rules — a hardcoded front+back tenting, then
  `prevailing_via_protection(pcb.vias)` — are both retired: measured over 886
  corpus boards a prevailing spec NEVER disagreed with the board's own setup, so
  it only wrote a redundant token, and the tool then read its OWN stamps back as
  "the board's convention" next run. The hardcoded default was worse than
  redundant: three boards (nanovoltmeter_marge, hexberry_fpga, pedal_404) declare
  `(tenting (front no) (back no))` board-wide and had every added via stamped
  tented — a fab error, hidden because KiCad's FACTORY policy is tented so the
  two agree on an ordinary board. When RE-PLACING a via, also pass
  `inherit_when_unspecified=True` (#741). An empty spec now emits nothing in
  every case (`kicad_writer.via_protection_sexpr`), so the via keeps inheriting
  the board's `(setup ...)` — what it had, and what the GUI side
  (`gui_utils.apply_via_protection`, early-return on an empty spec) has always
  done; `None` and `{}` used to stamp front+back tenting on KiCad 10 output,
  and the flag was the fix. It is still passed: it records at the call site
  that the via ALREADY EXISTED. Spell it `tenting_attrs=v.tenting_attrs,
  inherit_when_unspecified=True` — a keyword rather than a sentinel VALUE,
  because the repo's own idiom for carrying a spec is `dict(...)`, which would
  turn any dict-shaped sentinel back into a plain `{}` and silently restore the
  bug. **Every emit site must also keep the board's net DIALECT**, via the ONE
  resolver `kicad_writer.via_net_name(net_id, net_id_to_name)` (#749 D):
  `net_id_to_name` has no key 0 on ANY board, so a plain `.get` sends every
  no-net via down the numeric dialect. `docs/api-kicad-writer.md` has the table
  of which site passes what, and
  `tests/test_749_via_protection_emit_sites.py` walks the AST to catch a new
  site that forgets. **#748** is the parser half of the same story: its
  numeric-net via pattern had no gap for the protection tokens, so a numeric
  ref emitted next to a spec was a via `extract_vias` could not read back at
  ALL -- an invisible barrel, not just a lost spec. Both dialects now read the
  whole family in any position, and each via is matched inside its own
  paren-balanced block, so no pattern can run out of one via into the next (on
  a MIXED-dialect board -- which this repo's own fanout step produces -- that
  used to invent a barrel and swallow a real one). GUI side:
  `gui_utils.apply_via_protection(pcb_via, attrs)` writes, and
  `kicad_parser.pcbnew_via_protection_attrs(via, text_specs)` READS -- not the
  private `_pcbnew_via_protection_attrs`, which answers `{}` for every via on
  the shipping KiCad 10.0.0 because its SWIG wrapper omits the
  `TENTING_MODE_*` family (#751); the resolver falls back to the board file. `fab_notes.print_via_protection_record`
  prints the IPC-4761 note from the shared engines when a run ships vias in pads.
