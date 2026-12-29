# Router Stress-Test Runbook (per board)

You are stress-testing the KiCadRoutingTools autorouter on one real-world
open-source board. Follow the plan-pcb-routing skill methodology
non-interactively and record everything.

## Orchestration — drive the whole corpus with run_queue.sh

The whole corpus (every `boards_unrouted_set*/` on disk; `QUEUE_SETS="11 12"`
restricts it to those sets) is driven by ONE queue manager:

```bash
bash tests/stress/run_queue.sh [max_concurrency=8] [model=sonnet]
```

It keeps headless `claude -p` board workers in flight until every board has a
results JSON, deriving ALL state from disk — so it's safe to Ctrl-C and restart
(it skips finished boards and won't double-launch running ones). The first
argument is a CEILING: a new board launches only while the 1-minute load average
is under `QUEUE_LOAD_MAX` (default cores-2), at most one per minute, with a floor
of `QUEUE_CONC_MIN` (default 2) that always launches. Each worker is
`tests/stress/run_board.sh <board> <set> [model]`: a non-interactive agent that
follows THIS runbook, writes the results JSON + `FINDINGS.md` into the run dir,
captures `transcript.jsonl` and derives `agent_narrative.md` (a compact routing
decision trail, via `extract_narrative.py`), and drops a `.worker_done` marker
(`ok`/`NORESULT`). This replaces the older
manual approach (a parent launching one background `Agent` per board and
refilling on notifications) — the queue manager removes the drop-/stale-prone
notification stream entirely.

**Prereqs on a fresh machine:**
- Build the corpus first (README → "Pipeline" and "Board sets").
- Workers run `claude -p --dangerously-skip-permissions`, which the harness
  blocks by default. Authorize it once: add a Bash allow-rule for
  `bash tests/stress/run_board.sh:*` and `bash tests/stress/run_queue.sh:*`
  to your local `.claude/settings.local.json` (gitignored, so it is NOT
  inherited from a checkout — each user opts in themselves), or approve when
  prompted.

**Monitoring:** `bash tests/stress/stress_status.sh` — prints DONE/RUNNING/TODO
across every board, then whether `run_queue.sh`'s load rule would admit another
board now (`admit` / `hold` and why). (For detail: `QUEUE_STATUS.txt` is the
manager heartbeat; `runs_set<N>/<board>/worker.log` holds the wrapper markers +
stderr, the per-tool `*.log` files update live, and after the run
`agent_narrative.md` is the readable routing decision trail derived from
`transcript.jsonl`.)

**State signals** (what the queue and `stress_status.sh` use):
- DONE: results JSON exists.
- RUNNING: a process matches the run-dir path, OR the run dir was touched <3 h
  ago (covers the gap between a worker's commands AND a long single signal-route
  step on a big board that writes no intermediate files). Naive checks mislead — pgrep
  on tool names is noisy and case-sensitive (KiCad's interpreter is `Python`,
  wrapped by run_limited.sh), and run-dir mtimes go quiet during a long route —
  so don't rely on those alone.
- LOST: no results JSON AND not running (no matching process, and either the
  worker's `.worker_done` marker exists or the run dir has been idle 3 h) → the
  queue relaunches it. `queue_watchdog.sh`, which `run_queue.sh` starts, writes a
  stub FAILED results JSON once a board has been launched 3 times
  (`QUEUE_MAX_LAUNCH`) without producing one, so the queue always terminates.

### Manual fallback (driving by hand, no queue script)

If you must drive without `run_queue.sh` (e.g. orchestrating from a chat
session), launch one background board worker/agent at a time and admit by load
the way `run_queue.sh` does (a fixed 10 in flight drove an 8-core box's load
average past 20 and starved the route steps themselves — see the concurrency
note in `run_queue.sh`), refilling off `stress_status.sh` — NOT the notification
stream, which drops and duplicates. Interleave heavy and light boards so several
route steps don't coincide (heavy = dense 4-layer / many pads / BGA fanout);
`run_limited.sh`'s per-job RAM cap is the backstop. Derive
state from disk, never from tracked agent IDs (they are lost on context
summarization).

### Clean restart (re-run the whole corpus from scratch)

Don't delete prior results — archive them. For each set being re-run, move
`results_setN/` and `runs_setN/` to `*_archive_<timestamp>/`, then recreate them
as empty dirs. (The run dirs hold the recorded `redo_commands.sh` manifests that
every no-LLM replay and cloud A/B replays, so archiving them retires that set's
replay baseline too.) The originals (`boards_setN/`) and the stripped inputs
(`boards_unrouted_setN/`) are never touched. Also sweep stray top-level
`runs_*T0*` temp files. After that, the status script reports those boards as
TODO and the recipe above drives the rest.

## Paths

Every set shares this harness; pick the SET's paths and stay consistent
within a board. `<SET>` below is `_set<N>` (e.g. `_set1` for set 1, `_set2` for set 2).


**`<TOOLS_REPO>` below means the tools-repo directory whose ABSOLUTE path your
prompt already gives you** (the same path in "Run tools as: `python3 -u -X utf8
<TOOLS_REPO>/py_router/<tool>.py`" and in `--add-dir`). Substitute that absolute path
yourself wherever you see `<TOOLS_REPO>`; never type the literal string
`<TOOLS_REPO>` into a shell, and do not expect it to be set as an environment
variable.

- Tools repo (READ-ONLY — never write/modify anything here):
  `<TOOLS_REPO>`
- Skill to follow:
  `<TOOLS_REPO>/.claude/skills/plan-pcb-routing/SKILL.md`
- Input board: `~/Documents/kicad_stress_test/boards_unrouted<SET>/<BOARD>.kicad_pcb`
- Your working dir (create it): `~/Documents/kicad_stress_test/runs<SET>/<BOARD>/`
  ALL outputs, intermediates, and logs go here (NOT /tmp — parallel runs collide).
- Original (compare + ground-truth DRC): `~/Documents/kicad_stress_test/boards<SET>/<BOARD>.kicad_pcb`
- Final results JSON: `~/Documents/kicad_stress_test/results<SET>/<BOARD>.json`

  (`<SET>` is always `_set<N>`, e.g. set 1 → `boards_unrouted_set1/`, `runs_set1/`,
   `boards_set1/`, `results_set1/`; set 2 → `boards_unrouted_set2/`, `runs_set2/`,
   `boards_set2/`, `results_set2/`)

## Run artifacts: final snapshot and routing movie (#482)

At the end of each board's run the harness renders, into the run dir, via the
fast geometry renderer (`tests/stress/render_run.py` → `route_render`; no KiCad
/ kicad-cli / browser, ~2 s/board — this replaced the old kicad-cli +
headless-Chrome `board_layer_images` path):

- `<final-board>.png` — combined all-copper snapshot of the final board.
- `<final-board>_<layer>.png` — one snapshot per copper layer (plane vs signal
  at a glance; plane pours render natively).
- `routing.mp4` — the run's routing movie (`py_router/route_movie.py`): each
  step's copper in the order it was laid. The harness sets
  `KICAD_ROUTE_TRACE=1`, so every `route.py` / `route_diff.py` step leaves a
  `<board>_routetrace.json` and plays its plan of all nets coming about, then
  router event by router event (new copper
  white, restored cyan, ripped red and dashed); a step without one (planes,
  fanout) lands net by net. Seconds a board (zynq_ad9364's 12-step chain:
  43 s, 330 MB). Made only where `ffmpeg` is on PATH -- not in the cloud
  images; a GIF would hold every frame in memory -- so film a downloaded run
  dir by hand. `KICAD_ROUTE_TRACE=0` in the outer environment skips the traces.

Both the live worker (`run_board.sh`) and the no-LLM replay
(`redo_stress_test.py`) produce these automatically. By hand, for any run dir:

```bash
python3 tests/stress/render_run.py runs_set1/myboard   # the final board of the dir, and the movie
python3 tests/stress/render_run.py runs_set1/myboard --no-movie   # snapshots only
python3 py_router/route_movie.py runs_set1/myboard     # the movie only
```

The final board is an explicit `final*` board when there is one, and what the
finishing command (`autoroute.py <board> <out> --finish`) made of it, else the last
chain board, in the order the run's `redo_commands.sh` writes the boards. A
name cannot say it: tigard's chain writes `step2a_diffpairs` before
`step2_route`. A dir with no manifest falls back to `stepN` order in the
filename (`step6_route` or `board_step6_route`), or **write-time order** when a
chain names outputs semantically (`diff_groupA`, `planes`). The movie plays the
boards in that same order, and ends on the last.

## Building a board set (source → validate → prep)

How the `boards_setN/` (routed reference) and `boards_unrouted_setN/` (stripped
input) corpora are created from open-hardware GitHub repos. All tooling lives in
`tests/stress/`; board files live under `~/Documents/kicad_stress_test/` (NOT the repo).

**Pipeline:**
1. **Source + validate candidates.** Find `.kicad_pcb` files in open-hardware repos
   (enumerate a repo's tree: `gh api "repos/OWNER/REPO/git/trees/BRANCH?recursive=1"
   --jq '.tree[].path | select(endswith(".kicad_pcb"))'`; plus `gh search repos`).
   `curl -sL --fail RAWURL -o <slug>.kicad_pcb`, then gate each with
   **`validate_candidate.py <file>`** → one JSON line. Metrics come from **pcbnew**
   (KiCad's C++ loader), NOT the Python parser: pcbnew loads a 62MB/800fp/8L board
   in ~2s where the parser needs 30–100s+ (and hung unbounded on the biggest), and
   "loads in pcbnew" is what prep needs anyway. Reports copper layers / footprints /
   **off-board footprints** / routable_nets / a difficulty **tier**. Keep only
   `pass:true` (≥2 copper layers, ≥10 footprints, ≥20 routable nets, KiCad 6+
   file format, has an outline with ≤max(2,10%) footprints outside it). There is
   no upper layer bound: the `tier` field says where a board belongs, and
   `monster` (more than 8 layers or 500+ footprints) means a `setNmonster` set,
   not an ordinary one. NB: a full **DRC** run is the WRONG check for
   a *source* board — unrouted, it reports thousands of unconnected-net violations;
   validation is a structural load. Common rejects: KiCad v4/v5 format, git-LFS
   pointer files (tiny), Eagle/Altium repos (no `.kicad_pcb`), off-board footprints.
2. **Curate** a balanced mix (easy/medium/hard) with variety (distinct
   designers/chip families), no duplicates with existing sets. Keep `monster`-tier
   boards out of ordinary sets (too slow to route). **Verify each has a board outline**
   (`board_bounds` non-None) — some boards define no Edge.Cuts and are unroutable;
   swap them out.
3. **Manifest.** Each set has `manifest_setN.json` (list of `{repo, path, file,
   raw_url, github_url, layers_est, footprints, tier, packages, short_name, note}`).
   `fetch_setN.py` re-downloads all sources from it into `sources/github_setN/`.
4. **Prep** (needs KiCad's bundled python): `bash prep_setN.sh` runs
   `prep_set2.py <src> <routed_dst> <stripped_dst>` once per board (pcbnew segfaults
   if you batch several in one process). It normalizes the routed board →
   `boards_setN/<name>.kicad_pcb`, strips tracks/vias/zones + rebuilds Edge.Cuts →
   `boards_unrouted_setN/<name>.kicad_pcb`, and copies the sibling `.kicad_pro`.
   Every board needs a `.kicad_pro` (netclass); download it alongside the `.pcb`
   or generate a default.
   **From set35 on the prep scripts pass `--as-drawn`: the board stays as it is but
   for its tracks, vias and pours** -- the true outline (arcs, rounded corners,
   several outlines) wherever KiCad reads it as closed, the margin, rule areas,
   copper graphics, the openings drawn in mask and paste, what stands on User.1 and
   User.2 (the guide lines and keep-out areas our tools read), the copper layers'
   types, and vias of 1 mm drill and more, which are screw holes (locked); silk,
   fabrication, notes and dimensions on the board itself go. In the sets before it a
   rounded corner is square, a notch in the edge is filled in, the openings drawn on
   the board itself and the screw holes drawn as vias are gone, and every copper layer
   is typed `signal`: an old and a new set are not compared as if they were prepared
   alike.
5. **`assemble_corpus.py`** wires steps 2–4 together from
   `sources/candidates/curation.json` (`{name, set, slug, src, repo, raw_url,
   ...}`; `set` is the set's name, so `set26` and `set3monster` both work):
   copies sources into `sources/github_setN/`, best-effort fetches each sibling
   `.kicad_pro`, writes `manifest_setN.json`, and regenerates `fetch_setN.py` and
   `prep_setN.sh` with its MAP. It takes no arguments and acts on run.
   Idempotent: an existing manifest entry survives unless the curation re-adds
   its `short_name`.

**Validate the finished set** before routing: every unrouted board must be fully
stripped (0 segments/vias), have `board_bounds`, ≥10 footprints, ≥20 routable nets,
and a `.kicad_pro`. The `swig ... memory leak` lines from pcbnew during prep are
harmless.

## Rules

1. Invoke all tools as `python3 -u -X utf8 <TOOLS_REPO>/py_router/<tool>.py ...`
   (the engine and routing CLIs live in `py_router/` since #522; checkers such as
   `check_orphan_stubs.py` in `py_tools/`, placement steps in `py_placer/`, the
   harness's own scripts in `tests/stress/`) from your working dir. Tee every
   command's output to a log file in your run dir.
   **`-u` is mandatory, not cosmetic (#599):** without it stdout is fully
   buffered, so a step killed part-way — by a command timeout, the memory
   watchdog, or a crash — leaves an EMPTY log and the one artifact that would
   explain the kill dies with it (`usmu_smu`, sets-21-27 wave).
   MEMORY CAP (mandatory): prefix EVERY routing/fanout/plane/check command with
   the watchdog wrapper, e.g.
   `bash <TOOLS_REPO>/tests/stress/run_limited.sh python3 -u -X utf8 .../route.py ... 2>&1 | tee step.log`
   It kills the job at ~12 GB RSS, process plus direct children (exit 137,
   `MEMORY_LIMIT_EXCEEDED` on stderr; `LIMIT_KB` overrides). The cap was 4 GB
   until #422, which raised it because a legitimate fine-grid run on a big
   sparse board can peak several GB.
   Separately, the board-mutating tools self-record their invocations to
   `<run-dir>/redo_commands.sh` (run_board.sh sets `REDO_MANIFEST`) so the whole
   run can later be replayed deterministically with no LLM via `redo_stress_test.py`
   (issue #132; see `tests/stress/README.md`). Nothing extra to do for recording.
   The queue admits boards by load, not memory (`run_queue.sh`: a hard ceiling,
   default 8, under `QUEUE_LOAD_MAX`, default ncore-2), and the watchdog is per
   step, so it does not protect a small machine from several large steps at
   once. Size the machine from 12 GB per concurrently heavy step, not 4. Keep an
   eye on RAM.
   If a step is killed by the cap, that is an important finding: record it in
   `issues` (with the step and board), then try ONE cheaper variant (e.g.
   a coarser `--grid-step`, no retry round, or fewer nets); if that also
   blows the cap, mark the step as OOM and move on.
1a. PROJECT FILE TRAVELS WITH THE BOARD (#295): every board-mutating tool
   writes/updates a sibling `.kicad_pro` carrying the routed DRC floors. For a
   board that never had one, `python3 py_router/fix_kicad_drc_settings.py <board>` seeds
   and fills a correct project file.
1a'. NEVER `cp`/`mv`/alias BOARD FILES MID-CHAIN (zynq `final_board` lesson):
   only the recorded tools may create a `.kicad_pcb` in the run dir. A hand
   copy is invisible to `redo_commands.sh`, so it SEVERS the replay's
   file-dependency chain -- the pruned replay then silently seeds the copied
   board from the ORIGINAL run and grades stale copper as if it were current
   code (redo_stress_test now prints "WARNING: REPLAY CONTAMINATION" naming the
   hand-made board when this happened). If you
   want a canonical final name, make the LAST TOOL STEP write it as its
   `--output` (e.g. `... final_board.kicad_pcb`); record the final board's
   name in the results JSON. Every tool step's input must be a previous tool
   step's output (or the original seed input), chained by name.
1a''. PROJECT CUSTODY: if you stage/rename the pristine board into the run
   dir at all (e.g. `board0.kicad_pcb` -- prefer NOT to, per 1a'), the
   sibling `.kicad_pro` MUST be copied to the SAME STEM (`board0.kicad_pro`).
   A pro left under the original board name is invisible to every tool step,
   so the design's real DRC rules (min_copper_edge_clearance above all)
   silently vanish for the whole chain and a later step invents defaults --
   the openstint lesson (#338/#404: design 0.3 edge rule lost, 0.5 recorded,
   phantom kicad floods). Best practice: route directly FROM
   `boards_unrouted_setN/<board>.kicad_pcb` as the first step's input; its
   sibling pro then travels automatically (`fix_project_for_output` copies
   input-sibling projects at every step, and the replay seeder now carries
   `<board>.kicad_pro` for legacy stem-mismatched manifests).
1b. PARSER-PARITY VALIDATION (per board, start AND end): run
   `python3 <TOOLS_REPO>/py_tools/validate_pcb_data.py <board>`
   on the input board before any routing step, and again on the final board.
   It diffs the pcbnew-built PCBData (the GUI's model) against the text parse
   (the CLI's model) — the headless twin of the GUI's "Validate PCB Data"
   button; it re-execs into KiCad's bundled python by itself. A FAIL means one
   parser mis-models the board (custom pads, arc tracks, zones, bounds, ...):
   record the diff lines in the results JSON `issues` array and FINDINGS.md
   (it is a parser bug to file, not a board defect), then continue the run.
2. Follow SKILL.md's analysis steps (board stats, layers, fanout candidates,
   diff pairs via `list_nets.py <board> --diff-pairs --power`, power strategy,
   plan generation) but DO NOT invoke other skills and DO NOT ask the user
   anything — use the skill's inline name-pattern heuristics and your judgment.
   DESIGN RULES: also run `list_nets.py <board> --design-rules` and use the
   flags it prints. It now reports TWO tiers (#111/#115): the net-class defaults
   AND the DRC-enforced Board Constraints (`design_settings.rules`), combined
   with the JLCPCB fab floor into a "manufacturing floor". With no size flags
   the router routes at the board's Default net class from the sibling
   `.kicad_pro` (else 0.25 mm clearance / 0.5 mm via); those class values are
   drawing defaults, often wider than the board's own escapes allow, which boxes
   pads in and fails nets with "no rippable blockers" -- so pass the printed
   flags.
   - CLEARANCE: route at the Default NETCLASS clearance; a fine-pitch escape may
     drop toward the manufacturing floor (never below). Nets of other classes
     route at their own class clearance in the same call (the routing CLIs read
     every class from the sibling `.kicad_pro`, pairwise max as KiCad does).
     On `route.py` / `route_diff.py` / `route_planes.py` pass the value as
     `--clearance-ceiling <value>`, not `--clearance` (#530): the ceiling caps
     every class at it, while a bare `--clearance` sets only the Default class
     for that run, so a late step's wider `--clearance` routes wider than the
     floor an earlier step lowered the project to.
   - VIA: use the printed WORKING via (`--via-size`/`--via-drill` from the
     manufacturing floor = the board's `min_via_diameter` /
     `min_through_hole_diameter`, floored at the JLC min), NOT the net-class `via_diameter`. The net-class via
     is only a drawing default (a max), far too big for fine-pitch escape — using
     it everywhere was #115 (butterstick 0.8 vs the original's 0.45; lily58/crkbd
     QFN escapes need ~0.45-0.6, unroutable at 0.8).
   - FINE-PITCH ESCAPE VIA (4+ layer): for sub-~0.5mm-pitch BGA/QFN parts whose
     balls the standard via can't dog-bone/via-in-pad, pass the smaller
     `fine-pitch escape via` that `--design-rules` prints (e.g. 0.30/0.15, JLC
     advanced) as `--via-size`/`--via-drill` to THAT part's bga_fanout/route_diff
     (the route step's in-run finalize taps fine-pitch plane balls at the
     ROUTE step's via, so if it reports them unconnected, re-run that step
     with the smaller via). Keep the standard via for general route.py and
     the bulk route_planes pour (#99/#122).
   - PLANE FINALIZE (there is NO repair step since #562): every `route.py`
     run ends with an in-run plane finalize -- the same repair engine (pad
     taps + region joins), the plane-copper cleanup, and a KiCad-oracle
     completion verify, at the route step's own parameters, with stubborn
     nets joining that run's final reconciliation. So the old Step 5
     (repair_planes), Step 5c (reconnect the nets it ripped) and
     Step 5d (final plane verify) are all GONE from recorded chains: just
     make sure a route step runs LAST, and its finalize does all three.
     After it comes only the skill's finishing command ("Finish the board"):
     `autoroute.py <last board> <final board> --finish --given <input board>`,
     once, as the last command that writes the board.
     `KICAD_PLANE_FINALIZE=0` is the kill switch. The standalone
     `repair_planes.py` (engine now `repair_planes`, alias kept)
     is only for repairing a board routed OUTSIDE this chain.
     The GUI plan executor enforces the same rule -- it appends a final
     `route` step when copper-modifying steps follow the last plane step
     (ai_plan._append_final_plane_verify), and it SKIPS any legacy
     `repair_planes` step as a no-op.
   - TRACK WIDTH: the net-class `track_width` is a MINIMUM (keep it for the signal
     baseline); real boards widen power/high-current nets to many distinct widths
     (2-4mm buses) — widen those explicitly via `--power-nets`.
   A fine-pitch component's fanout NOTE still overrides locally for its nets.
   NOTE: qfn_fanout.py's width flag is `--width` (`--track-width` is an alias);
   its `--clearance` is the foreign-pad clearance its stubs keep (a stub that
   would graze is shortened or dropped).
3. Skip GND return vias / impedance / length matching unless the board
   obviously needs them (DDR memory). Keep `--add-gnd-vias` OFF to keep runs
   comparable. Skip schematic sync. Skip teardrops.
4. Plane strategy per skill: GND (+ main power rail if 4+ layers) as planes.
   2-layer boards: GND plane on B.Cu. 4+ layer: planes on inner layers.
   Pour them FIRST, before fanout and routing (skill Step 1, #562).
   Exclude plane nets from FANOUT with `"!GND"`-style patterns (match the
   board's actual net names, e.g. "!/GND", "!AGND" — check the power listing
   first); that exclusion is also what marks those balls for plane-drop vias.
   Do NOT exclude them from the ROUTE step (#562): the route step takes
   `--nets "*"` INCLUDING the plane nets — their pads weld into the pour via
   pour-launch and the run's in-run plane finalize taps whatever the fill
   cannot reach. Pass every poured net in `--power-nets` with a width, which
   is where the finalize's welds and taps get their size.
   NET-COVERAGE INVARIANT (mandatory, plan-pcb-routing Step 5b): the route
   step's `!X` exclusion set must equal the Step-2b impedance nets, and every
   poured net must appear in `--power-nets`. A net excluded from routing and
   not poured silently gets ZERO copper and the run "completes" with it fully
   unrouted (this dropped ottercast_audio's GNDA 0/23); since #562 the twin
   failure is a poured net MISSING from the route step, which strands every
   one of its pads because nothing welds them to the pour. Secondary grounds (AGND/GNDA/
   DGND tied to GND through one 0Ω/ferrite — find the tie in the power listing)
   get their OWN pour region (sharing an inner layer is fine), NOT merged
   into GND and NOT left out. COVERAGE GATE at the end: `check_connected.py`'s
   "Unrouted net with N pads" list must be empty except for justified single-pad/
   NC nets — any multi-pad net there is a coverage defect to fix, not a stat to report.
5. Fanout: only for BGA/PGA/QFN/QFP components per the skill's depth rule.
   Through-hole connectors/DIPs don't need fanout.
   FIX VERIFICATION (issues #79/#80, fixed): fanout tools now write name-style
   net refs on KiCad 10 boards and the parser merges mixed styles. After each
   fanout step, still run
   `python3 <TOOLS_REPO>/tests/stress/fix_mixed_net_refs.py <fanout_output.kicad_pcb>`
   — it should report "rewrote 0 numeric net refs". If it reports >0, that is
   a REGRESSION: record it prominently in issues with the count.
   Heed the fanout tool's fine-pitch NOTE (issue #97 warning): use the
   suggested --grid-step/--clearance/--track-width for that component's nets.
   ESCAPE LAYERS (BGA/PGA): bga_fanout.py defaults to `--layers F.Cu B.Cu`
   only. On 4+ layer boards you MUST pass the board's inner copper layers too,
   e.g. `--layers F.Cu In1.Cu In2.Cu B.Cu`, or deep balls can't escape and are
   silently dropped (only the ~2 outer layers' worth of nets fan out — this
   capped ottercast_audio at ~23%). When an inner layer carries a solid plane,
   keep the escapes off it with `--layer-costs` (a NEGATIVE value forbids the
   layer, #288) rather than by shortening `--layers`. Either forbids it -- a
   negative entry filters the layer out of the engine's list exactly as
   omitting it would -- but the cost vector is the one `route.py` also takes,
   so the plane map is derived once, and a positive weight can price a layer
   instead of deleting it. `--layers[0]` cannot be forbidden at all (the top
   escape layer is where edge escapes are placed). qfn_fanout.py is
   perimeter-only and doesn't need this.
   ESCAPE COMPLETENESS (issue #122): bga_fanout.py ends with
   `JSON_SUMMARY: {"requested","escaped","failed","unescaped_nets",...}`.
   ALWAYS parse it. If `failed > 0`, balls were DROPPED (removed from output;
   they resurface later as signal "no rippable blockers"). Retry the fanout with
   `--clearance` at the manufacturing floor (from --design-rules, e.g. 0.1) —
   this is the common cause regardless of pitch: an 0.8 mm-pitch BGA drops balls
   at --clearance 0.2 (a 0.2 mm track won't fit the ~0.45 mm inter-ball gap) but
   escapes all of them at 0.1. If still short, add the fine-pitch escape via /
   smaller --track-width. On a DENSE, fully-populated array the channel router
   over-subscribes the between-row channels (e.g. ulx3s 22x22 drops ~20); the
   default `--escape-method auto` then retries with `underpad`, which routes each
   ball UNDER the pad field on inner layers, and keeps whichever escapes more. If
   balls still drop, re-run with a small via/track (e.g. --via-size 0.35
   --track-width 0.12 --clearance 0.1), forcing `--escape-method underpad` if
   you want that engine alone. Underpad routes diff pairs single-ended and skips
   power/plane nets (plane them first).
   Do not start signal routing while balls are dropped.
   DECOUPLING-CAP OPTIMIZE (issue #130): ONCE after ALL BGA/PGA fanouts have
   completed (escaped == requested) and BEFORE signal routing -- not after each
   one: the pass is board-global, and per-BGA runs compound cap displacement
   (each run re-seeds at the moved position) and change what later fanouts
   route around (cap pads are escape obstacles). Run
   `python3 py_placer/place_fanout_clearance.py <fanned>.kicad_pcb <out>.kicad_pcb
   --clearance <floor>` (same clearance as the fanout). A foreign-net fanout via
   landing under a decoupling cap is a real PAD-VIA at the floor; this moves
   those caps clear, each to the place that serves it best (near its pin, a pad
   on a via of its net or under a ball of it, so that a later power/GND via is
   shared), and leaves the others where they are. It reads each via's real size
   from the board, only moves 2-pad parts near a BGA, and never overlaps caps. It
   prints `resolved R/V initial violations; K unresolved`, with `(F freed by via-nudge)` when the #313 last resort moved
   a via to free a boxed cap; `resolved` is graded at the END of the pass and
   credits both mechanisms (#746). Unresolved caps are still grazing foreign
   copper (via, track or pad) and need a manual nudge; a `Re-grazed by this
   pass's own connector copper:` line names the ones that were clean before
   the nudge, i.e. copper this step drew rather than copper the board arrived
   with. Feed `<out>` into the next step; verify with
   `check_drc.py <out> -c <floor>` (PAD-VIA drops).
6. Diff pairs: if `--diff-pairs` reports pairs, route them with route_diff.py
   AFTER fanout and BEFORE signal routing (gap from --design-rules; use
   --no-gnd-vias). CRITICAL: a pair whose pads are on a BGA/PGA being fanned
   out MUST be escaped by bga_fanout itself, which finds the pairs by the names
   of their nets and leads P and N out side by side on one layer; pass it the
   pair step's `--diff-pair-gap <gap>`. If you exclude the pair nets from fanout, the balls
   never escape and route_diff fails to launch from the deep balls ("no valid
   position at any setback"); route_diff then only connects the escaped stubs.
   Pairs NOT on an array package (e.g. between connectors) don't need fanout.
   If pair detection looks like a false positive (e.g. random net names that
   happen to end in P/N), note it as a finding and skip those.
7. DRC AT THE MANUFACTURING FLOOR (#111): grade DRC with the `check_drc.py`
   flags `--design-rules` prints (`--clearance <floor> --hole-to-hole-clearance
   <floor>`), NOT the net-class clearance and NOT a hardcoded 0.25. The floor is
   the JLC fab spacing minimum (the board's `min_clearance` is an unreliable
   edit-floor — sometimes 0, sometimes a stale large value — so it is not used).
   Fine-pitch escapes are routed down to this floor, so checking at it stops them
   reading as violations (the dominant set-1/set-2 DRC source) while still
   flagging anything genuinely sub-manufacturable.
   GRADE AT THE HOLE-TO-HOLE YOU ROUTED AT. The drill hole-to-hole minimum is
   only met if the via placers were *given* it: pass `--hole-to-hole-clearance
   <floor>` to route.py / route_planes.py / repair_planes.py, then
   grade at that SAME value. Grading at a hole-to-hole the routing never enforced
   invents phantom VIA-VIA-SAME-NET / VIA-DRILL-HOLE violations — the routed vias
   were never asked to meet it (a board routed without the flag shows 0 at its
   routed setting but dozens when graded at a forced 0.25). This is the
   hole-to-hole case of the general rule (grade at the value you routed at, never
   a stricter one): route AND grade at the floor so the two match and the result
   is genuinely manufacturable.
   AUTO-GRADE: `check_drc.py` now reads the routed clearance from the output
   `.kicad_pro` (the routing steps record the smallest clearance any step actually
   used — incl. auto-stepped fine-pitch taps — as `min_clearance_used` in
   JSON_SUMMARY and write it to the project DRC floor), so a bare `check_drc.py
   <out>` grades at the clearance you routed at. Keep passing the explicit
   `--clearance <floor> --hole-to-hole-clearance <floor>` for controlled A/B
   replays where you want a fixed, reproducible grading value regardless of the
   per-board project.
   BASELINE: before routing, run check_drc.py on the unrouted input at the same
   floor and record the count — real boards have pre-existing pad-to-pad
   proximity that is not the router's fault. Report post-route DRC as total AND delta.
   GROUND-TRUTH BASELINE (do this too): run `check_drc.py
   ~/Documents/kicad_stress_test/boards_set<N>/<board>.kicad_pcb --clearance <floor>
   --hole-to-hole-clearance <floor>` on the ORIGINAL human-routed board (SAME
   floor flags) and record that count as `drc.original_routed_violations`. That —
   not 0 — is the achievable floor under our DRC model (the originals carry a few
   clearance-independent hole-to-hole/pad violations: e.g. megadesk 1, piantor 6).
   Judge our routing's DRC against the ORIGINAL's count at the same floor, not against 0.
   KICAD-CLI CROSS-CHECK (MANDATORY on the final board, #316): run
   `python3 tests/stress/kicad_drc_compare.py <final>.kicad_pcb` -- it stages a
   copy with the netclass clearance equalized to the routed clearance (raw
   kicad-cli grades at the DESIGN netclass and storms phantoms), runs
   `kicad-cli pcb drc` on the copper classes, and diffs against check_drc.
   Record the kicad count and any KICAD-ONLY items in the results JSON
   (`drc.kicad_violations`, `drc.kicad_only`); KICAD-ONLY shorting_items are a
   red-alert finding (check_drc false negative -- the #324 offset-pad class
   shipped real shorts on boards check_drc graded clean). The one exception is
   KiCad's `<no net>` item on a part's own graphic copper against the net of
   that part's own pad (a SOT-89 tab its pad's net routes onto, #995): not a
   short, listed by check_drc under WARNINGS as `footprint own copper`, and
   reported by the cross-check on its own `#995` channel. A `<no net>` item on
   any other net stays KICAD-ONLY and is real. Two caveats: a
   kicad-cli "0" does NOT clear an *overlap/short* finding (KiCad 10
   net-unifies touching copper on load -- verified minimal repro, #260/#264;
   check_drc stays authoritative for touching-copper overlaps), and
   copper_edge_clearance on edge-connector fingers is design intent, not a
   routing defect. The no-LLM replay grader (ab_replay_grade.py) now records
   the same fields automatically.
   `--baseline <unrouted input>` subtracts the input's items from both
   engines, one for one, matched by position and then by (type, net pair).
   It cancels only what both boards report identically, so a PILE is a poor
   baseline: its pad-on-pad items are not the placed board's, and KiCad
   reports a part's footprint-inherent items (pads against its own net-less
   EP) in different numbers there (#1333).
   CONNECTION_WIDTH (#406): the cross-check also grades KiCad's min-copper-web
   class, SEPARATELY from the copper classes (check_drc has no counterpart --
   the artifact lives in KiCad's own float-borderline web measurement, so web
   items never count as KICAD-ONLY). KiCad ships the checker OFF
   (min_connection 0, warning severity); the staged copy turns it on at the
   author's min_connection when set, else the project's min_track_width (the
   post-route ledger floors it at the smallest object on the board). Recorded
   as `kicad_connection_width` (None = not graded: no recorded floor) +
   `connection_width_min`; ab_replay_grade compares the count per board (connw
   column) and gates the A/B verdict on its delta -- only when both arms were
   graded at ONE floor (#2118): the ledger lowers each arm's floor to the
   thinnest track that run laid, so two floors are two rulers, and such a
   row is flagged `web floors differ` with its delta left out
   (`ab_replay_grade.web_delta`, which ab_wave_report shares).
   STARVED_THERMAL (#1334): a pad whose thermal relief resolves fewer spokes
   than `min_resolved_spokes` is reported as its own channel too
   (`kicad_starved_thermal`, `thermal=N` on the board line, a
   `STARVED-THERMAL REF.PAD` line per item), at the PROJECT's severity --
   staging leaves it as the author set it, KiCad's default is error -- and
   baseline-subtracted. Report only: it was filtered as benign, so a DONE
   board shipped two starved-thermal errors nothing named. It is not in the
   copper match, the CONSISTENT verdict or the exit code; read it before
   calling a board done.
8. OOM REGRESSION CHECK (issue #81, fixed): the obstacle-map polygon pass is
   now chunked; DEFAULT grids should stay well under the 12 GB cap on every
   board. Use the default --grid-step unless component pitch demands finer.
   A MEMORY_LIMIT_EXCEEDED kill at the DEFAULT grid is a REGRESSION — record
   the command and RSS prominently. EXCEPTION: a board-global route at a fine
   grid (e.g. --grid-step 0.05) on a physically large 4+ layer board is the
   KNOWN issue #109, not a #81 regression — note it against #109 and, if you
   need a fine grid there, scope it per-component/region instead of board-wide.
   BGA-zone check (issue #82, fixed): keyswitches/diodes/thermal-via arrays
   should no longer be detected as BGA zones. Try WITHOUT --no-bga-zone
   first; if non-array footprints still get zones (or array parts lose
   them), record it as a regression with the detection printout.
9. Routing params: start with skill defaults. For boards with fine-pitch
   (<0.65mm) components, consider `--grid-step 0.05` and/or smaller clearance
   (record what you chose and why). For dense/2-layer boards use the skill's
   difficult-board params (`--max-ripup 5 --no-bga-zone`). Do NOT pass
   `--max-iterations`: #529 dynamic iterations is default ON and self-extends
   a progressing search to a 1e7 ceiling, so a fixed budget only caps it.
   `--max-ripup` above 5 is measured WORSE (each extra rip level risks a
   victim whose corridor is taken while it is out).
10. One retry round allowed: if routing fails some nets, re-run per the skill's
   "Diagnose and Retry" table (use the same output->input chaining) with
   **`--nets '*'`, NOT a hand-listed set of the failed net names**. route.py
   skips nets that are already fully connected, so a wildcard retry attempts
   exactly the nets still broken -- same work, same result, and it stays correct
   for any router. A hand-listed retry freezes THIS run's failure identity into
   the manifest: every future replay hands the baseline a rescue fitted to its
   own failures while any engine change, failing a different net, gets its
   failure shipped and healthy nets retried (RUNBOOK rule 5 -- 25% of the corpus
   is already contaminated this way). Name nets only when the naming IS the
   experiment (the skill's failed-first split), and expect that board to be
   unusable for A/B. Record both attempts. If the failures are CONGESTION (rippable
   churn, many fails clustered in one channel, or "boxed in by static obstacles"
   at fine pitch), route signals at the FAB FLOOR (skill: "Route signals at the
   FAB floor by default"). KEY POINTS: (a) thinner is monotonically better on
   dense boards — more nets complete AND faster (ottercast: 0.127mm=122 nets/2.7s
   vs 0.2mm=103 nets/6.5s), so route thin from the start, no widen-back sweep.
   (b) The fab floor is the fab's PHYSICAL track minimum (JLC 0.0889mm/3.5mil;
   0.127mm/5mil = safe zero-cost default), NOT the board's min_track_width and NOT
   the "manufacturing floor" track that --design-rules prints (it clamps track to
   max(board_min, JLC) so it can read 0.2 — that clamp is the bug; the via and
   clearance floors it prints are fine). Going BELOW the board's min_track_width is
   intended — the human ottercast board routes 0.127mm under its own 0.2mm
   constraint. (c) Re-run the WHOLE signal step thin (not just failed nets — their
   blockers are the already-routed wider tracks), keep power/impedance nets wide,
   add a finer --grid-step for fine-pitch escapes; if still congested step the
   width down further toward 0.0889.
10a. RIP AUTHORITY IS A LAST RESORT, NOT A RETRY DEFAULT (#600). `--rip-existing-nets`
   and `--force-reroute` are permission to DESTROY already-routed copper, and a rip
   whose restore is refused leaves that net broken. In the sets-21-27 wave this was
   the single largest source of lost connectivity — larger than routing failure
   itself (7 of 99 boards; `bms_sensor` turned a 3-pad problem into a 20-pad one,
   `spartan6_4layer` lost 20 nets all of their copper). **Scoping `--nets` does NOT
   protect you** — `ftdi_debug_toolkit` regressed from a retry naming three nets. It
   is the rip PERMISSION, not the route scope. Order of preference: (1) re-run the
   whole signal step THINNER per rule 10 — destroys nothing; (2) a PLAIN retry with
   `--nets '*'` — the in-run #103 escalation already grants itself targeted authority
   over the exact blockers the log named (one outside `--nets` only if small and with
   no pour), so you usually need no flag at all;
   (3) `--rip-existing-nets <the named blockers>`; (4) `'*'` only as a last resort,
   and never with `--force-reroute` over a large net list — that combination is the
   `spartan6_4layer` shape. The engine now backstops this: a run that ends net-worse
   prints `IMPROVEMENT GATE … REVERTED` and restores the input board. **If you see
   that, the step did not fail to run — it ran and was REJECTED.** Do not re-run it
   with more authority; change the approach or accept the open nets and report them.
   Assert on the `JSON_IMPROVEMENT_GATE:` line (`lost`/`gained`/`verdict`) rather
   than reading prose, and record a REVERTED step in `issues`.
11. Verification (always, on the final board):
    - `py_router/check_drc.py <final> --clearance <floor> --hole-to-hole-clearance <floor> 2>&1 | tee drc.log`
      (manufacturing floor from `--design-rules`, per step 7; note the flags used)
    - `py_router/check_connected.py <final> 2>&1 | tee connectivity.log`
    - `py_tools/check_orphan_stubs.py <final> 2>&1 | tee orphans.log`
11b. COMPARE-TO-ORIGINAL (always, final step): run
    `python3 <TOOLS_REPO>/tests/stress/compare_to_original.py
     --ours <final> --orig ~/Documents/kicad_stress_test/boards_set<N>/<board>.kicad_pcb
     --json 2>&1 | tee compare.log`
    It contrasts OUR routing with the human-routed original (vias, total copper
    length, track-width strategy, layer balance, nets-with-copper) and prints
    SUGGESTIONS for what to change in our routing/approach. Fold its
    `JSON_COMPARISON` blob into the results JSON `comparison` field and copy its
    suggestion lines verbatim into the `suggestions` field. The original is the
    ground truth for a manufacturable board; treat large via/length/width/
    layer-balance gaps as router-improvement findings, not just board facts.
12. Budget: ~3.5 h wall-clock for the whole board, and a HARD 3-hour cap
    per command: if a single tool invocation passes 3 h — even with its log
    still growing — kill it, record the elapsed time + command as a runtime
    finding, and continue with the previous step's output. Aggressive params
    (deep --max-ripup at fine grids) can grind
    for hours; a board that's still making progress is fine, but one that
    cycles 1M-iteration A* exhaustions with no net newly connected (issue #211:
    ulx3s) is wedged, not slow. NEVER end your turn while
    a routing command is still running — you will be terminated and the run
    orphaned. Run commands in the FOREGROUND, and **pass an EXPLICIT timeout on
    every routing/fanout/plane command: `timeout: 10800000` (3 h, this rule's
    per-command cap). This is required, not an upper bound you may ignore
    (#599).** `run_board.sh` raises the Bash tool's maximum to that value by
    exporting `BASH_MAX_TIMEOUT_MS=10800000`. Without it the maximum is 600000
    (10 min), and a call that reaches it is MOVED TO THE BACKGROUND and stopped
    10 min later. So a step over ~20 min dies even if you then poll for it,
    which is how rein_r1 lost its first route attempt (2026-10-09). The Bash
    tool's DEFAULT timeout is 120000 ms — two minutes — while a route step
    routinely takes 3-20x that (`faderbank_16nx` 316 s, `wisweep_driver` 264 s,
    `crazyflie_fpga_deck` 189 s). Omitting the timeout killed at least one
    attempt on 21 of the 99 boards in the sets-21-27 wave; the kill takes the
    launching shell with it, so `run_limited.sh` reports it as
    `BACKGROUNDED_STEP_ORPHANED` and it reads like a hang or a rule-12
    violation when it was neither. The wrapper now prints the elapsed time and
    a "the caller's timeout is too short" hint when it dies far short of the
    3-hour cap — believe it, and re-run with the timeout rather than retrying
    the same way or blaming the router. **Outside `run_board.sh`** (a session
    whose maximum is still 600000), a step that may run past ~20 min cannot be
    waited out in the foreground. Launch it detached from the start --
    `STRESS_ALLOW_ORPHAN=1 nohup bash run_limited.sh <cmd> > <step>.log 2>&1 &`
    -- and poll with `until ! pgrep -f "<unique-cmd-fragment>" >/dev/null; do
    sleep 10; done` calls that each end inside the cap, until the process exits.
    Then read its log and continue. Big/dense boards (FPGA/USB3-class: daisho, large BGAs)
    can legitimately spend 30-90+ min in a single signal-route step — that is
    slow progress, NOT a hang. Only kill a command once it shows no log growth
    AND no output-file size change for >45 min, and record it as a hang.
    **This is ENFORCED, not advisory:** `run_limited.sh` carries an orphan guard.
    It cannot see the `&` (that lives in your shell), but when the launching shell
    exits it detects the re-parent to init, writes `ORPHANED_STEP.txt` into the run
    dir, prints `BACKGROUNDED_STEP_ORPHANED`, and KILLS the step with exit 138 —
    its output would never be graded, and a killed process never runs
    `redo_record`'s atexit hook, so the replay record is lost too (that is how
    ottercast_audio, abn6502 and pcie_test_edge were lost on 2026-08-06). Poll in
    the foreground as above instead. Escape hatch for a deliberate detached run:
    `STRESS_ALLOW_ORPHAN=1` (warns once, does not kill); grace period
    `ORPHAN_GRACE` seconds, default 60.
13. If a tool crashes (traceback), capture the full traceback in the JSON
    issues list. A crash is a valuable finding, not a failure of your task —
    continue with remaining steps if possible.
14. The JSON_SUMMARY line printed by route.py/route_diff.py has structured
    routed/failed counts — parse it for the results JSON.
15. TIMING (for run-to-run comparison): at your VERY FIRST action capture
    `T0=$(date +%s)`. Time EVERY routing/fanout/plane/check command — wrap as
    `s=$(date +%s); <cmd> ...; echo "step_wall=$(($(date +%s)-s))s"` (works with
    the run_limited.sh wrapper and background+poll too: record start before
    launch, end at DONE) — and put each elapsed value in the matching
    `steps[].wall_s`. Just before writing the JSON, compute
    `AGENT=$(($(date +%s)-T0))`. Then fill: `timing.agent_wall_clock_s`=AGENT
    (TOTAL wall-clock, INCLUDING model thinking + driving between commands),
    `timing.tool_exec_s`=sum of all `steps[].wall_s`,
    `timing.thinking_driving_s`=AGENT-tool_exec_s, and set
    `wall_clock_total_s`=AGENT. These let us compare both raw tool cost and
    end-to-end agent cost across runs.
16. GRADE YOUR ACTUAL FINAL BOARD. `drc.final_violations` (and `connectivity`)
    MUST come from `check_drc.py` + `check_connected.py` run on the EXACT
    `.kicad_pcb` produced by your LAST board-mutating step (including any `fix`/
    rip-up/reconnect retry). Never report a grade taken from an earlier step — a
    late step (esp. `route.py --rip-existing-nets`, #284) can corrupt a clean board
    (artix_dc_scm: `step5d`=0 → `step5e_fix`=519 shipped as "0"). This is a stress
    test of the FULL CHAIN: report the honest final and let us SEE the DRC errors —
    do NOT revert/cherry-pick a cleaner earlier board to lower the count. A step
    that INCREASES DRC is a valuable finding: keep it as the final, report the true
    number, and record the regressing step + command in `issues`. (The harness
    independently re-grades your final via `grade_final.py` → `authoritative_grade.json`
    and marks `MISGRADE` in `.worker_done` when your self-report disagrees.)

## Results JSON schema

```json
{
  "board": "<BOARD>",
  "layers": 2,
  "routable_nets": 0,
  "plan": {"fanout_components": [], "diff_pairs": [], "plane_nets": [], "plane_layers": [], "notes": ""},
  "steps": [{"name": "", "cmd": "", "wall_s": 0, "outcome": ""}],
  "timing": {"agent_wall_clock_s": 0, "tool_exec_s": 0, "thinking_driving_s": 0},
  "routing": {
    "nets_attempted": 0, "nets_routed": 0, "nets_failed": 0,
    "completion_pct": 0.0,
    "multipoint_pads_connected": 0, "multipoint_pads_total": 0,
    "vias": 0, "route_time_s": 0.0,
    "failed_nets": [], "retry_improved": false
  },
  "diff_pair_routing": {"pairs_attempted": 0, "pairs_routed": 0, "polarity_swaps": 0},
  "planes": {"nets": [], "unconnected_pads": 0, "isolated_regions": 0, "repair_outcome": ""},
  "drc": {"baseline_violations": 0, "original_routed_violations": 0, "design_clearance": 0.0, "final_violations": 0, "delta": 0, "by_type": {}},
  "connectivity": {"fully_connected": false, "detail": ""},
  "orphan_stubs": 0,
  "comparison": {"design_clearance": 0.0, "ours": {}, "original": {}},
  "suggestions": [],
  "wall_clock_total_s": 0,
  "issues": ["crash/hang/bogus-output/parser findings, each with 1-3 sentence detail"]
}
```

## Final report (your last message)

Return a compact summary: completion %, DRC delta (vs the ORIGINAL routed
board's count at the design clearance), connectivity verdict, the
compare-to-original highlights (vias/length/width/layer-balance vs original),
timing (agent_wall_clock_s + tool_exec_s), plus the `issues` and `suggestions`
lists verbatim. No file dumps.

## Surveying the human placements

`tests/stress/placement_survey.py` measures where the corpus's human designers
put each functional group: power conditioners against their power entry and
the edge, crystals, ESD parts, decaps, LEDs, buttons, connectors and mounting
holes, plus orientation and alignment habits. Its roll-up is in the
"Functional groups" section of
`.claude/skills/plan-pcb-placement/references/placement-lessons.md`; re-run it when
the corpus grows.

```bash
python3 tests/stress/placement_survey.py run --sets 1-30 --jobs 6 --out rows.jsonl
python3 tests/stress/placement_survey.py report rows.jsonl
```

## The bus boards check (`bus_boards.py`, not run by default)

`python3 tests/stress/bus_boards.py [--cases A,B] [--out DIR] [-j N] [--set K=V]`
runs the bus step (`awx/route_bus.py`, `--inproc`) on each
board in `tests/fixtures/bus_boards` (pre-bus inputs, planes poured, gzipped with their
`.kicad_pro`/`.kicad_dru`). `manifest.json` holds each board's SIZES alone -- the
routing CLIs' flags of its chain (`--clearance-ceiling`, `--track-width`,
`--fanout-track-width`, `--via-size`, `--via-drill`, and a floor such as
`--hole-to-hole-clearance` where the chain set one) -- and no `--bus`: the step finds the
buses itself (`route_bus.bus_plan`, at those sizes) and routes them all in one call, each
source's buses one group (one search finds every bus's ends and the arrays' fanout, and
every bus is routed on that shared field at the same time). `python3 awx/route_bus.py
BOARD --find SIZES` prints the plan the step will take -- the buses, the parts it leaves
to the router, each with why -- before an hour is spent on it. The board the step hands
on is graded against its input (`awx/route_bus.board_grade`, read off the board, not the
step's own count) for three things: every bus net's pads on the bus's own parts one
piece of copper (`check_connected.check_net_connectivity`, zones credited; a net's pads
elsewhere -- a termination, a test point -- are left to the chain's later steps), no DRC
violation the step made (the bus nets' own and the board's past those it came with), and
no ball of the buses' arrays walled in. Exit 0 when every board is clean on all three;
the table and `OUT/report.json` name the open nets, the DRC count, the walled balls,
each bus's grade, and the time.
It is an hour or more of routing, so `tests/run_all.py` does not collect it (it lives
under `tests/stress/`); run it before committing a change to the bus step (`awx/`),
and `--set K=V` runs every board under a setting. A group of several buses starts a
routing process per bus: keep `-j` so the processes at once stay within the machine's
routing budget.

## Replaying & A/B (no LLM)

Each board's `runs_set*/<board>/redo_commands.sh` records every board-mutating
command (fully-quoted argv + `# cwd=`), so a run replays deterministically with no
LLM. A step run under env knobs carries them as a leading `NAME=value` prefix
(#1302; interpreter, kicad-cli, directory and harness variables are left out,
`env_knobs.replay_env_knobs`), which `redo_stress_test.py` applies as the
replayed step's environment; a manifest recorded before #1302 has no prefix
and replays at the defaults. A replay runs the tools of the **checkout it is started from**, whatever
absolute path the manifest recorded — this is how you A/B an engine change (`--recorded-engine` runs those
at the recorded path, `--remap` / `--extra-remap` another checkout's). DRC is always
graded at each board's own routed `--clearance` (parsed from the manifest); never
grade stricter or you manufacture phantom grazes.

**When the CLI drops a flag, migrate the corpus — do not add a compatibility
shim.** Manifests are replayed verbatim, so a removed flag kills the chain in
argparse. `python3 tests/stress/migrate_manifests.py [ROOT] [--apply]` rewrites
them in place (dry-run by default, idempotent, surgical: it excises only the
flag and leaves every other byte alone, because the corpus is NOT under version
control). It is scoped per script — the #562 pass touched only `route_planes.py`
lines (54 of 459 chains, 63 `--rip-blocker-nets`) and deliberately left
`repair_planes.py` lines alone, since that engine still has those
flags. Extend its table when a future flag goes.

- **One board:** `python3 tests/stress/redo_stress_test.py
  runs_set1/<board>/redo_commands.sh --workdir <fresh-dir> --continue-on-error`.
  `--workdir` runs every command in the fresh dir (relative outputs chain there;
  the absolute source board still resolves) — prefer it over bare `--remap` so a
  recorded `# cwd=` can't overwrite the original run. `--skip-checks` drops the
  `check_*` steps (grade the final yourself) -- but not a `check_join
  --keep-staged`, which writes a board the chain continues from and is a copper
  step to every manifest reader (#1637); `--verbatim` replays superseded
  retries too (default prunes to the file-dependency chain). A command its tool
  refused writes nothing and is not kept in the manifest (#1640: the recorder
  takes back a command that wrote nothing); an older manifest's refused command
  is skipped when the tool's own parser refuses it. A file the command names
  (`--intent`, `--fab-overrides`) is judged where the replay RUNS it -- in
  `--workdir`, or with `--remap` applied, after the side files are seeded --
  never in the recorded folder (#1776).

- **Whole set, graded (full chain):** `python3 tests/stress/ab_replay_grade.py
  --set ~/Documents/kicad_stress_test/runs_set1 --out <wavedir> --label new
  [--jobs 4]`. Replays every board in parallel, grades each final for DRC + conn,
  writes `summary.json` (a JSON list of per-board dicts). Boards within a wave run
  in parallel; **waves must be sequential** (they share git state). Compare two
  waves: `ab_replay_grade.py --compare OLD/summary.json NEW/summary.json`.
  `--regrade <wavedir> --set <runs_setN>` re-grades finals without re-routing.
  - **The recorded runs are the baseline** (rule 1 below), so to A/B HEAD against
    them you run ONE new wave -- but compare it against the recorded boards
    RE-GRADED with today's grader, never against a stored `summary.json` (a few
    `runs_setN/` dirs carry one from an old wave; it predates later grader and
    manifest changes). `python3 tests/stress/cloud_replay_sets.py --sets setN
    --only baseline` builds that baseline on this machine, spending nothing: it
    symlinks the recorded finals into `<out>/_baseline/setN/` and re-grades them
    there, so the corpus's own files are never rewritten.

- **Whole corpus, diff-pair stages only:** `python3 tests/stress/redo_diff_stage.py
  [boards...] [--jobs 4 --stagger 8] [--out-dir ~/Documents/diff2]`. Auto-detects
  boards whose manifest has a `route_diff.py` step, replays only fanout +
  `route_diff` (truncated through the last non-help `route_diff` line), and flags
  any board with deferred/failed pairs, DRC violations, or no output — copying
  flagged boards' `kicad_*` to `--out-dir`. Much faster than the full chain; use it
  when the change only touches fanout / diff-pair routing.

- **Whole set, from a mid-chain step (reuse a prior wave's upstream boards):**
  `python3 tests/stress/partial_replay_from_planes.py --set runs_setN --seed
  <prior_wave>/setN --out <fresh_wave>/setN [--only b1,b2] [--from-script route_planes.py]`.
  Cuts each board's manifest over at the first `--from-script` command (default the
  first `route_planes.py`), stages the boards that step reads from upstream out of
  `--seed` (with every `copy_board.SIBLING_EXTS` sibling: the `.kicad_pro` DRC
  floors, the `.kicad_dru` rules and the brief), and replays only the tail via
  `redo_stress_test`. Grade the finals yourself (`ab_replay_grade.py --regrade` or
  `kicad_drc_compare.py`). It saves work only when the cutover comes late in the
  chain. Since #562 the pour runs FIRST and the chain ends in the route step whose
  in-run plane finalize does the plane repair, so the default cutover replays
  nearly every recorded chain whole; `--from-script route.py` cuts at the first
  route step and skips the pour, fanout and diff-pair stages before it.

Rule of thumb: full-chain regressions → `ab_replay_grade.py`; diff-pair
regressions → `redo_diff_stage.py`; changes that act only in the route step or
later (e.g. its plane finalize) → `partial_replay_from_planes.py --from-script
route.py` (reuses a prior wave's upstream boards); grading-only changes →
`ab_replay_grade.py --regrade` (no replay at all).

## Corpus-scale A/B and bisect on the cloud (no LLM, ~$1/arm)

`ab_replay_grade.py` and `ab_wave_driver.py` run locally and grade what YOUR
machine can chew through. These two run the same replays on rented cores, keep
the routed boards, and are what you want for "did this change help across 150
boards" and "which commit broke connectivity".

- **`cloud_replay_sets.py`** — replay whole sets on Modal, KEEP the finished
  `.kicad_pcb` (with its `.kicad_pro`/`.kicad_dru` siblings), and A/B against a
  baseline. Six stages, pick with `--only`: `plan` (prices it, spends nothing) /
  `upload` / `run` / `harvest` / `baseline` / `compare`.

  **The image carries KiCad by default (since 2026-08-23).** `--with-kicad` is
  the default and builds on `kicad/kicad:10.0.6`, so the **oracle legs actually
  run**. `--no-kicad` builds `debian_slim` instead, and there every oracle leg
  is **DEAD, not degraded** -- `oracle_reconnect` returns `available=False` the
  moment `find_kicad_cli()` is None -- so a change acting through the finalize
  audit or the plane/oracle recheck measures as exactly zero on such a
  wave. Prefer the default unless you are deliberately reproducing an old one.

  A KiCad wave suffixes its label `-kc`, because the results volume RESUMES by
  arm name and arm = label + sha: two waves at the same commit differing only by
  the image would otherwise share rows, which is precisely the
  "the baseline was not the baseline" failure `arm_name()` exists to prevent.
  The same holds between KiCad versions: `KICAD_SWEEP_KICAD_IMAGE` overrides the
  default image, and a wave on any other image is labelled `-kc-<tag>` instead
  (`-kc-10.0.0`), so it cannot resume another version's rows.
  The default moved from `10.0.0` to `10.0.6` in #1224, and the default is read
  from the code at the arm's commit, so a wave at an earlier commit ran 10.0.0
  under the same plain `-kc`. When one arm of an A/B predates #1224 (a baseline
  at an older merge-base, say), set `KICAD_SWEEP_KICAD_IMAGE` to one image for
  both arms. An older harness still passes the variable to `modal_app.py`, but
  prints `kicad/kicad:10.0.0` on its `image :` line whatever the container runs
  and leaves the tag out of the arm name.

  **The five slowest boards are left out by default** (`--limit -5`): they
  set an A/B's wall clock, hours past every other board, and without them a
  sets 1-28 arm finishes inside an hour. "Slowest" is each
  board's NEWEST harvested cloud replay time (`sweep_lib.load_cost_table`
  reads `cloud_*/_raw/`), so it follows the code's own speed; a board with no
  replay yet falls back to its original stress run's agent-session time and is
  never dropped on that alone. `--limit 0` runs every board, and `--boards`
  runs the boards it names. The run prints which boards it dropped. An A/B's
  two arms drop the same boards only when both launch from the same harvests,
  so launch the control and the branch together, or pass the same `--exclude`
  to both.

  Note the crate is built IN the image. When `rust_router/Cargo.toml` is ahead
  of the latest release tag (i.e. a crate bump whose binaries are not published
  yet) `build_router.py` skips the prebuilt and compiles from source -- rustup
  is installed for exactly this, at the cost of a ~10 min cold build that Modal
  then caches.

  ```bash
  # where does HEAD stand vs the recorded runs, sets 10-19?
  python3 tests/stress/cloud_replay_sets.py --sets set10-set19
  # one arm with a knob changed (rides the ARM SPEC -- containers do NOT
  # inherit your shell's env)
  python3 tests/stress/cloud_replay_sets.py --sets set10-set19 --label smoothoff \
      --env KICAD_SMOOTH_ROUTE=0
  # or a routing_defaults constant, patched in the container's own repo copy
  ... --label hw19 --defaults HEURISTIC_WEIGHT=1.9
  # or a CLI DEFAULT: a replay only exercises it where the recorded step
  # omitted the flag, so strip the flag from every step of that tool, on
  # BOTH arms (each container rewrites its own manifest copy; the corpus
  # volume is untouched, and the label gains a -strip<hash> suffix)
  ... --label qfnbase --strip-flag qfn_fanout.py:--clearance
  # or the AUTOROUTER: one autoroute.py per board, on the input its recorded
  # chain started from, in place of that chain
  ... --label auto --autoroute --no-baseline
  ... --label autorules --autoroute --autoroute-args "--board-rules" --no-baseline
  ```

  A change to `autoroute.py`'s own steps shows only in autorouter arms: no
  recorded chain of sets 1-28 runs them (most of the benchmark sets 31-33 are
  recorded as one `autoroute.py` run). An autorouter arm's chains differ from
  every replay arm's, so pair two of them, or one with a replay arm, by
  `pair_arms.py BASE NEW --any-final`.

- **`corpus_bisect.sh`** — score ONE engine commit across the corpus, for
  bisecting a regression: `bash tests/stress/corpus_bisect.sh <sha> <tag>`.
  5-6 points bracket a 38-commit range for under $10. It ships today's harness
  with `py_router/` and `rust_router/` checked out at `<sha>` (a worktree under
  `$SCRATCH`, default `/tmp`), pins the image's prebuilt router to that commit's
  crate release, and launches detached the `plan,run` stages of
  `cloud_replay_sets.py` as arm `bis<tag>-kc` (`bis<tag>-kc-<image>` when
  `KICAD_SWEEP_KICAD_IMAGE` picks another image; the launch line prints it) into
  `<stress>/cloud_<arm>`:
  `SETS` (default `set10-set19`), the `LIMIT` cheapest boards (default 130) or a
  fixed `BOARDS=a,b` list. Harvest and compare it afterwards with
  `cloud_replay_sets.py --sets <same> --arm <arm> --out <stress>/cloud_<arm>
  --only harvest,baseline,compare`.

- **`cloud_arms_to_sweep.py`** — score a knob screened as SEPARATE
  `cloud_replay_sets.py` arms. Each arm lands in its own wave dir, and the
  wave-dir readers (`ab_wave_report.py`, `--compare`) do a two-wave roll-up
  with no chain pairing, no rescue-clean cell and no `--hard` split — i.e.
  without rules 3, 5 and the congestion dilution below. Merge the arms into
  one sweep json and score them with the tool that applies all of it:

  ```bash
  # one control arm + one knob arm, launched separately, at the SAME commit
  python3 tests/stress/cloud_replay_sets.py --sets set1-set5 --label dirs250
  python3 tests/stress/cloud_replay_sets.py --sets set1-set5 --label dirs5 \
      --defaults DIRECTION_PREFERENCE_COST=5 --no-baseline
  python3 tests/stress/cloud_arms_to_sweep.py \
      ~/Documents/kicad_stress_test/cloud_dirs250-kc_<sha> \
      ~/Documents/kicad_stress_test/cloud_dirs5-kc_<sha> --out sweep_dirs.json
  python3 tests/stress/modal_sweep/rank_arms.py sweep_dirs.json --drop-rescue-clean
  ```

  (A wave dir is `<stress>/cloud_<label>_<sha>`, and the default KiCad image
  adds `-kc` to the label.) It merges each wave's REGRADED grading with the
  `_raw` provenance the local regrade drops (`arm`, `steps`, `rescue_steps`,
  `patched_defaults`) — feed rank_arms the regraded rows alone and you silently
  disable its arm identification, its chain-identity guard and its rescue cell
  at once. Rows the regrade could not re-score (`regraded: False`, still
  carrying their cloud grade) are dropped rather than paired against
  locally-graded rows, per rule 2; `--keep-cloud-graded` keeps them. On a wave
  banked before 2026-08-23 or launched `--no-kicad` that cloud grade's
  `drc_real` is the no-KiCad fallback (raw check_drc minus accepted edge items).

  **Launch the arms at ONE commit and do not commit in between.** The image is
  `git archive HEAD`, so a commit landing between two launches makes the arms
  differ by more than the knob — the arm name records the sha it was launched
  at, so check that both wave dirs carry the same one.

  **The upload stage now checks two things before anything is spent
  (2026-09-19).** A set already on the volume was never re-uploaded, so a
  board repaired locally after its set went up replayed the OLD manifest in
  every later arm, silently (butterstick: a 3-command manifest that dies on a
  file no command produces, while the local 11-command chain verified fine).
  The stage lists each present set's run dir on the volume once and compares
  every manifest's SIZE with the local one -- a stale or absent board is
  named and re-uploaded (`upload_corpus.py --sets S --boards ...`; `--dry-run`
  only reports; `--no-verify-corpus` skips). Size is a proxy: an edit that
  keeps the byte count exactly is invisible to it. A re-upload changes the
  chain those boards replay, so every EARLIER arm is chain-mismatched on
  them from then on -- re-run the baseline arm as well. The first live run
  of the check (2026-09-19) found the volume's sets 6-10 still carried the
  manifests from before the 09-03 `--clearance` -> `--clearance-ceiling`
  rewrite: every cloud arm since, the v0.22.1 validation included, replayed
  those sets under the old bare-clearance semantics (both arms of each A/B
  alike, so the deltas stand; the absolute numbers do not match a local
  replay). And a local manifest with
  no `# cwd=<stress>/runs_<set>/<board>` line is REFUSED by name: the cloud
  placer stages the corpus at that path, so such a board raises inside its
  container after the arm is launched and paid for -- a manifest re-recorded
  from somewhere else (a scratchpad) carries that directory as its cwd, and
  the fix is to rewrite the line(s) to the board's own run dir.

  **Manifests recorded before #530 read `--clearance` as a ceiling.** Since
  decision 2 an explicit `--clearance` IS the Default class for the run;
  before, it capped every class at `min(class, value)`, so a late chain step
  saying `--clearance 0.2` after an earlier step had lowered the project's
  Default class to 0.1 routed at 0.1. Replaying such a manifest on a post-#530
  engine measures that semantics change on top of the engine (rp2040_dev: 3
  nets that fit at 0.1 do not at 0.2). For an engine-only A/B ride the replay
  knob in the arm spec:

  ```bash
  python3 tests/stress/cloud_replay_sets.py --sets set1-set5 --label legacy \
      --env KICAD_CLEARANCE_LEGACY_CEILING=1
  ```

  The knob is for replay arms only; a real run wanting that reading passes
  `--clearance-ceiling`.

  **The recorded manifests were rewritten on 2026-09-03** (`runs_set*/*/
  redo_commands.sh`, 1509 lines in 400 manifests): on `route.py`,
  `route_diff.py`, `route_planes.py` and `repair_planes.py` every
  `--clearance X` became `--clearance-ceiling X`, which is exactly the reading
  those runs were recorded under. Fanout, placement and grading commands keep
  `--clearance`. So a plain replay of a recorded manifest routes like the
  record without the knob; the knob remains for manifests recorded elsewhere.
  Graders that read the routed floor off a manifest accept either spelling
  (`ab_replay_grade.route_clearance`).

  **After editing recorded manifests, check the volume has them.** A cloud
  arm replays the volume's copy, so one launched after an in-place rewrite
  that never reached the volume measures nothing new (the first `final2` arm,
  before the upload stage's size check existed, did exactly that). The size
  check above now re-uploads any manifest whose byte count changed; re-upload
  by hand only an edit that keeps the size, or when launching with
  `--no-verify-corpus`: `python3 tests/stress/modal_sweep/upload_corpus.py
  --sets setN --boards b1,b2` (extraction overwrites whole files), and confirm
  with `modal volume get kicad-corpus /runs_setN/<board>/redo_commands.sh`.

  Likewise for the escalation ladder: `KICAD_FAB_TIER_DEFAULT` and
  `KICAD_ESCALATION_DEFAULT` set the default of the two flags a manifest
  omits. The shipped defaults are now `auto` / `fab` (the pre-#857 ladder,
  disclosed), so the knobs matter when a future default moves again or an
  arm wants the hard tier (`standard` / `board`) on manifests that pass
  neither flag. The clearance knob plus these two replayed the pre-#530
  manifests under the old policy on the new engine -- the engine-only arm of
  the 2026-09-03 four-way A/B (old engine / new engine old policy / new
  engine new policy), which read -3 real DRC / -11 incomplete nets.

### Building the corpus yourself (contributors, #1918)

The corpus is not redistributed: the boards belong to their authors, and most
of their repos name no licence. What the repo carries is the recipe -- each
set's `manifest_setN.json` (upstream repo, path, and a `raw_url` pinned to a
commit), `fetch_setN.py`, `prep_setN.sh` -- and every board's recorded routing
chain, in `tests/stress/corpus_chains/<set>/<board>/redo_commands.sh`. From
those anyone can build a corpus and run the A/B on their own Modal account.

```bash
pip install modal && modal setup          # once: your Modal account
python3 tests/stress/build_corpus.py      # sets 1-28 into $STRESS_DIR
```

`build_corpus.py` downloads every board from its upstream repo, strips it with
KiCad's bundled python (`--kicad-python`, else `$KICAD_PYTHON`, else the
installed KiCad), and installs the chains into `runs_<set>/<board>/`
(`--chains-only` does only that last part). Prep runs
one board at a time, a few seconds each; the whole corpus takes about 3 GB of
disk (sources included), and `--sets set10,set11` builds some sets. Each set takes `fetch_setN.py`'s download, so a repo that
has since disappeared drops its boards; they are listed at the end and are
simply absent.

**The designers' own rules.** 39 of the boards have custom rules (`.kicad_dru`) at
their source that the corpus was built without: widths, clearances, pair gaps, and on
four of them lengths or skews. Every routing step and every grade reads that file, so
with it a board is routed otherwise. `build_corpus.py --rules` puts the files beside the
boards that have none (`corpus_rules.json` lists them, each with its address and what it
holds), in the sets of `--sets`: 23 boards in sets 1 to 27, 16 in `set1monster`,
`set2monster` and `set3monster`. Do it for both arms of a comparison or for neither: no
figure from before compares with one from after.

Then the A/B: one arm at the commit your branch starts from, one at your
branch, with the same boards left out, then pair them. The image is a clean
checkout of the commit you launch from, so commit first and run each arm from
its own checkout (a `git worktree` is the easy way to have both). The first
arm uploads the corpus to your `kicad-corpus` volume.

```bash
SLOW=abn6502,covg_patchclamp,mez_rx,butterstick,zynq7020_som
python3 tests/stress/cloud_replay_sets.py --sets set1-set28 --label base \
    --no-baseline --limit 0 --exclude $SLOW    # from the base checkout
python3 tests/stress/cloud_replay_sets.py --sets set1-set28 --label mine \
    --no-baseline --limit 0 --exclude $SLOW    # from your branch
python3 tests/stress/pair_arms.py $STRESS_DIR/cloud_base-kc_<sha> $STRESS_DIR/cloud_mine-kc_<sha>
```

`pair_arms.py` and `ab_wave_report.py` name the boards on which KiCad has
violations our check has not (`kicad_only`), marked `!!` above a handful: look
at such a board before any other figure, because `drc_real` is what our check
sees, and a board it read wrongly is 0 there in every arm.

After the per-board net and DRC deltas, `pair_arms.py` prints the arms' cost:
wall seconds, CPU seconds and peak RSS (totals, CPU per tool, and the `--top N`
boards each moved most). Judge a speed change by CPU seconds, which a busy
cloud host inflates far less than wall time; each row records its host's CPU
model, and a board whose two rows ran on different models is marked `*`,
since CPU seconds compare only on the same processor.

Run `--only plan` first: it spends nothing and checks every board is found
(on a fresh corpus it cannot price the run, having no replay times yet).
`--limit 0 --exclude` replaces the default `--limit -5`, which picks the five
slowest boards from replays you do not have yet. With those five left out, an
arm of sets 1-28 costs a few dollars and finishes in under an hour. If your branch changes `check_drc.py`, regrade the base arm with
your grader before pairing (`modal_sweep/regrade_arm.py`), so both arms are
graded the same way.

**Compare your two arms with each other, never with someone else's numbers.**
Your corpus is close to the maintainer's but not identical: a board may have
changed upstream since its chain was recorded, a different KiCad writes a
slightly different stripped board, and every prep gives the board fresh random
uuids. Within one corpus the comparison is exact, and the rules below apply as
they do to any A/B (per-board spread is +-2..3 nets).

### Per-net via sizes: `pernet_via_ab.py`

Per-net via sizes (#530: a net drawn at its own class / rule via) are live only
when route.py runs without `--via-size`, and 396 of the 403 recorded route
steps pass one -- so `cloud_replay_sets.py` never exercises them, and a change
to them A/Bs as a perfect null. `tests/stress/pernet_via_ab.py` replays one
recorded route step per board with `--via-size`/`--via-drill` stripped:

    python3 tests/stress/pernet_via_ab.py select                    # boards where per-net vias go live
    python3 tests/stress/pernet_via_ab.py launch --label NAME [--only a,b]
    python3 tests/stress/pernet_via_ab.py collect --label NAME

`launch` deploys the sweep's image (clean `git archive HEAD` + KiCad) as the
base arm and applies the working tree's `git diff HEAD` in the fix arm's
container, so launch BEFORE committing the change. One spawn per (board, arm);
each writes its own result to the `kicad-pernet-ab` volume, so a dropped link
loses nothing. `collect` downloads to `<corpus>/pernet_ab/NAME`, grades both
arms with the base checkers (shorts the run created = shorts absent from the
graded input), and stops the app once every board is in. After editing the
tool, `modal app stop pernet-via-ab -y` before relaunching: warm containers
keep serving the previous code.

### Rules that make these trustworthy

1. **The baseline is the RECORDED RUNS, re-graded — not an archived `ab_*` wave.**
   The corpus gets re-recorded: after the #562 pours-first reshape every one of
   sets 10-19's 150 boards produces a different final output than the 2026-07-28
   wave did, so diffing against it mixes a different PLAN in with the engine
   delta. `--baseline recorded` (the default) compares like with like; preflight
   refuses a wave whose chains disagree.
2. **Grade both sides on the same terms.** Comparing a row graded one way
   against a baseline graded another measures the GRADER, not the engine: it
   once reported "DRC +40 worse" when the truth was "-37 better".

   **A KiCad wave is graded in the cloud, and harvest keeps that grade.** Since
   2026-08-23 `--with-kicad` is the default (now `kicad/kicad:10.0.6`), so the
   containers carry a `kicad-cli` grader of their own, checked to agree with a
   local one of the same version (drandyhaas, 2026-08-31, both 10.0.0). Keeping
   the cloud grade does not violate this rule: the rule is same-TERMS, and same
   terms is exactly what a shared grader gives. It is shared only while both
   arms were graded on one KiCad version, so harvest re-grades the kept boards
   locally when this machine's `kicad-cli` is a different version from the
   image's, and always on a wave built without KiCad; its `grading:` line says
   which it did. `--local-regrade` forces the local re-grade,
   `--no-local-regrade` forbids it. A re-grade keeps what the RUN measured
   (timing, steps, arm, and the diff-pair counts, which only the replay log
   carries), so it never zeroes them.

   **The baseline arm can be re-graded in the cloud too.** `--regrade-baseline`
   re-grades on this machine; `modal_sweep/regrade_arm.py` runs the same
   `ab_replay_grade.py --regrade` per kept board on Modal, in the image built
   from a checkout's HEAD (`KICAD_REGRADE_REPO` picks the checkout, i.e. the
   grader), and writes a new arm on the results volume that `pair_arms.py`
   pairs like any other. Use it when the change under test touches a grader
   (`check_drc`, the connectivity checker) and the baseline arm was graded by
   an older one.

   What the rule still forbids is mixing GRADERS, and that is what the "+40
   worse / -37 better" incident actually was -- a wave whose `drc_real` had
   fallen back to raw DRC, paired against a kicad-cli baseline. So the regrade
   remains mandatory for a wave banked before 2026-08-23 or launched
   `--no-kicad`: those rows' `drc_real` is the no-KiCad fallback (raw check_drc
   minus accepted edge items, no kicad-cli reconciliation), and nothing about a
   shared grader applies to them.
3. **Compare arms only on boards that replayed an IDENTICAL chain** — same step
   count and same final board. A short chain grades artificially WELL, because
   nets its missing steps never attempted are not counted as incomplete.

   **Do NOT pair on `nets_total` as reported.** It is not a property of the
   board: check_connected's "Checking N routed nets" counts only nets that ended
   up with COPPER, so a net an arm fails entirely drops out of that arm's total
   and reappears under "Unrouted nets". The same board therefore reports a
   different total per arm (butterstick: 310/314/316/316 on an identical 16-step
   chain — all 317 once the unrouted are added back), and pairing on it discards
   exactly the boards WITH unrouted nets, i.e. the congested ones. On the #590
   sets 1-10 wave that dropped 40 of 103 boards carrying ~85% of all the
   incompleteness and turned a -48 result into -8. `ab_replay_grade._completion`
   now reports the corrected census; `rank_arms.gradeable_nets` reconstructs it
   for rows banked earlier. Known residual: a one-pad net that picks up plane
   copper counts as routed but never appears among the unrouted (which grades
   >=2-pad nets), leaving a rare +-1 that only a census emitted by
   check_connected itself can fix.
4. **Score connectivity on `nets_incomplete` ALONE.** It already counts unrouted
   PLUS connectivity-issue nets. `nets_incomplete + conn` (which the sweep's
   screened-stage gate used to score) counts every connectivity-issue net twice,
   pricing "failed to connect a net" at double "lost the net's copper entirely".
   Grading on `conn` alone is wrong from the other side: a net that loses its
   copper LEAVES the conn bucket for the unrouted one, so conn can fall while the
   board got worse. `rank_arms.py <sweep.json>` applies all of this — paired
   verdict per arm, W/L, DRC reported beside it rather than folded in.
   A net the BOARD makes unroutable is in NEITHER bucket: check_connected names
   it apart, and the grade records it outside `nets_incomplete`. Two kinds:
   only pads OFF the board outline missing (#291, `nets_offboard`); open only
   at a pad the design shorts to another net (`check_pads.
   pads_shorted_as_drawn`, `nets_overlap`). A wave graded before these counted
   them in `nets_incomplete`, so against such a baseline those boards read
   better by exactly that count; regrade the baseline (`--regrade-baseline`) or
   add the two back. `nets_art` counts the opens KiCad reports only where
   net-tagged copper art no route reached (#659): a route step gives such an
   island a terminal, so they are routable and stay IN `nets_incomplete`.
5. **A recorded RESCUE step biases the board against any change — 25% of the
   corpus has one.** Chains often end with `route.py ... --nets '/CM4
   GPIO/GPIO22' '/CM4 GPIO/SD_CMD'`: the nets that failed *in the run being
   recorded*, retried at a tighter clearance or width. The baseline replays that
   run deterministically, so the rescue lands exactly on its failures and the
   board finishes clean; an arm that routes differently fails a DIFFERENT net,
   which the frozen list never retries, so its failure ships while healthy nets
   get retried. None of that measures routing — in production the retry is
   authored AFTER seeing what failed; only in replay is it pinned to one arm's
   failure set.

   The bias bites hardest where the rescue leaves the baseline nearly clean:
   no headroom to win, every displaced net a loss. Measured on both #590 waves,
   that cell punished EVERY arm — sets 11-20: +2..+8 per arm over 22 boards
   holding 2 baseline failures; sets 1-10: +3..+6 over 16 boards holding 4.
   Congested rescue boards still discriminate (they keep showing arm-ordered
   differences), so only the clean ones are unmeasurable. Removing that cell
   alone moved the sets 11-20 winner from -2.5% (p=0.15) to -5.2% (p=0.046).

   `ab_replay_grade` records `rescue_steps` per board; `rank_arms.py` reports
   the cell and drops it with `--drop-rescue-clean`. Report it either way —
   silently dropping boards is how a knob talks itself into a default.
6. **A two-board result is not a default change.** Per-board run-to-run spread is
   +-2..3 nets (the same config measured 7 and 5 on consecutive runs), so single
   boards cannot resolve anything smaller. Two defaults were shipped and reverted
   on this exact mistake.
7. **Arm names carry the source commit**, so resuming re-uses banked rows only
   within one commit; the launch-time name is recorded in `<out>/arm.txt` because
   HEAD moves between stages when another session commits.
8. **A manifest records COMMANDS, not the recording shell's environment.** A
   `KICAD_*` export the driving agent set as a workaround replays as unset --
   the recorded timing/outcome can then be unreproducible at ANY commit.
   core64_logic (#625) "replayed in 4 min historically": the original run only
   terminated because its agent exported `KICAD_DYNAMIC_ITERATIONS=0` mid-run;
   every replay ran the shipped default and burned the 3 h cap. Before trusting
   a recorded run as a baseline, grep its `transcript.jsonl` for `KICAD_`
   exports (the timing sidecar cannot tell you).
9. **A net no step of the final lineage scopes is the CHAIN's, not the
   engine's.** One board's recorded GND step routed GND alone and leaned on its
   end-of-run reconciliation to enroll 35 other pad-deficit nets; #734 scoped
   that reconciliation to the requested nets, so its replays then shipped 34
   of them open with every step reporting success, while the recorded
   baseline (made by the old engine) shows them connected. `ab_replay_grade` now
   records `lineage_scope` per board (`unscoped`, `unscoped_input_copper`,
   `pour_only`, `unmodelled`), prints a `LINEAGE SCOPE:` line when a board has
   unscoped nets, and `--compare` names such boards. It reads each lineage
   step's scope through the tool's own parser and net expansion; run it over
   manifests alone with `python3 tests/stress/lineage_scope.py
   runs_set*/*/redo_commands.sh` (parses, routes nothing). Fix such a board
   by fixing its manifest, never by reading its open nets as an engine delta.

## Exact-fill timing census (#831)

`kicad_exact_fill.refill_islands_ex` runs pcbnew's ZONE_FILLER under
`EXACT_FILL_TIMEOUT` (300 s); on expiry `plane_fragility` (and the GUI's
`kicad_parser._live_fill`) fall back to the drawn zone OUTLINES, so which
geometry the router priced depends on whether pcbnew finished on THIS machine.
#831 asked whether a deterministic pre-flight predicate over
`kicad_oracle._fill_cost_key` -- `('fill', zones, pads, footprints, bbox)` --
could separate "will finish" from "will not". The answer had to be measured,
and the tool that measures it is general:

```bash
python3 tests/stress/fill_timing_census.py --out fills.jsonl --timeout 1800 \
    --workers 2 ~/Documents/kicad_stress_test/runs_set*/*/*planes*.kicad_pcb
python3 tests/stress/fill_timing_census.py --report fills.jsonl   # table + separation
```

One JSONL row per board: the signature, extra features (segments, vias,
copper layers, summed zone-outline area, file size), the fill's wall and
child-CPU seconds, and the `RefillStatus` reason. The corpus is read in place
(the refill stages every board into its own temp dir). `--report` prints the
sorted table and, for each candidate predicate, the largest threshold that
still refuses every over-budget board, the under-budget boards it would
wrongly refuse, and the margin between the two populations.

**The recorded census (`tests/831_fill_timing_census.json`, 2026-09-04, Apple
M3 8-core, KiCad 10.0.0, timeout 1800 s, 2 workers).** Population: every
route-step INPUT carrying zones in the recorded corpus runs -- 383 pour-step
outputs, 398 last-step routed boards, 18 in-repo `kicad_files/` boards; 790
distinct files, 100% `ok`, 0 parse failures (no `('path', ...)` signatures).

| | fill wall s | child CPU s |
|---|---|---|
| median | 2.0 | -- |
| p99 | 13.8 | 9.9 |
| max (duodyne_z80_proc step4, 1 zone, 1289 pads, 18847 segs + 3280 vias) | 116.7 | 55.8 |
| boards >= 150 s (half the budget) | **0** | 0 |
| boards >= 300 s | **0** | 0 |

Wall times were measured under contention (other sessions ran ~4 CPU-bound
processes on the same 8 cores; the slowest board's wall is 2.1x its CPU), so
they are an OVERestimate of an idle machine.

**Verdict: does not separate, and nothing to separate.** No board reached the
budget, so the "will not finish" class is empty on this machine and a
threshold could only be an extrapolation. And the signature does not rank
fill time: Spearman with fill seconds is 0.07 (zones), 0.18 (pads), 0.25
(bbox area), 0.27 (zones x area) -- while the slowest board has **20
signature twins** (every component within 2x of its own) that fill in a
median **4.0 s** (max 14.1 s). What separates it from them is the copper the
fill must clear -- 22127 segments+vias against the twins' median of 155 -- which
`_fill_cost_key` does not carry; even the best feature measured (zone area x
segments+vias) reaches only 0.43. A predicate over the signature therefore
has no threshold with provenance, and none was implemented: the machine-
dependent fallback is DISCLOSED instead (`JSON_SUMMARY.plane_fragility`,
`docs/api-routing-config.md`). `tests/test_831_fill_preflight_census.py` pins
these numbers as a change detector; re-record with the tool above (and
`--report`) if the corpus or the fill engine changes, and re-ask the question
if the census then shows a board near the budget or a signature component
above ~0.5.

## Multi-set waves & release sign-off

`ab_replay_grade.py` grades **one set**. A release decision (should this become a
tag?) spans the whole corpus and more than one baseline, which is what these two
add. Both keep `ab_replay_grade`'s grading semantics and `summary.json` schema, so
they interoperate with `--compare` and `--regrade`.

- **`ab_wave_driver.py`** — replays many sets under ONE global queue, so `--jobs`
  boards stay in flight **across set boundaries** (`ab_replay_grade --set` drains
  each set's tail to idle before the next starts — over 11 sets that dominates).
  It calls `ab_replay_grade.do_board` per board, so grading, the per-board
  `--clearance`, and the #405 baseline subtraction are unchanged.

  ```bash
  # candidate wave, sets 1-11, 5 boards in flight at all times
  nohup caffeinate -s python3 -u tests/stress/ab_wave_driver.py wave \
      --out ~/Documents/kicad_stress_test/ab_main_0728a --label head --jobs 5 \
      --cost-baseline ~/Documents/kicad_stress_test/ab_main_0726a \
      > ~/wave.log 2>&1 &

  # re-grade an existing wave in place with today's grader (no re-routing)
  python3 tests/stress/ab_wave_driver.py regrade \
      --out ~/Documents/kicad_stress_test/ab_main_0726a --label base --jobs 5
  ```

  Scheduling: **`--order name` is the default** — plain corpus order, by set then
  board name (numeric sets sort 9 before 10). Prefer it: the Nth board of a wave
  is the same board every run, two waves' logs interleave comparably, and a wave
  killed part way through covers a predictable prefix. Order never affects
  grading (routing is deterministic and each board is independent), so this costs
  only wall-clock.

  `--order lpt` is the opt-in alternative — longest-processing-time-first from
  `--cost-baseline`, so the corpus's multi-hour board starts at t=0 instead of
  stranding idle cores at the end. Shorter makespan, but run order becomes
  data-dependent (it shifts whenever the baseline changes), so waves stop being
  comparable board-for-board. Use it only when wall-clock genuinely matters.

  **Memory admission caps the heavy boards at `--heavy-slots` at once (default
  4; `0` = no cap)** — a board is heavy when its peak in the `--cost-baseline`
  wave exceeds `--heavy-mb` (default 2500; without a cost baseline no board is).
  ~11 corpus boards exceed 2.5 GB and one peaks at 6.6 GB; several together on
  an 8 GB box swap and get workers OOM-killed, surfacing as NORESULT rows hours
  in, so set `--heavy-slots 1` there. A low value serialises the tail, though:
  a corpus wave ends with its heavy boards, and at 1 they drain one at a time.
  A blocked heavy board does **not** hold a worker slot — the scheduler starts
  the next eligible board — so `--jobs` stay in flight, but that *is* a
  reordering.

- **`ab_wave_report.py`** — rolls a candidate wave up against one or more
  baseline arms, all sets at once, ranking the per-board regressions.

  ```bash
  python3 tests/stress/ab_wave_report.py \
      --new  ~/Documents/kicad_stress_test/ab_main_0728a \
      --base 0726a=~/Documents/kicad_stress_test/ab_main_0726a \
      --base dp250=~/Documents/kicad_stress_test/ab_dp250
  ```

  Grades on `drc_real` / `nets_incomplete` / `kicad_connection_width` /
  `diff_pairs_coupled` (negative is better except diff-pairs) — never raw `drc`
  (counts pre-existing input copper) and never `conn` alone (a net that loses its
  copper entirely moves from the conn bucket to the unrouted bucket, so `conn`
  can drop while the board got worse). `drc_real` holds clearances, shorts and
  copper where the board allows none (`drc_keepout` of it), each minus the
  input's; what it does not hold is in the row's `left_out`, kind by kind
  (`kicad_drc_compare.py`'s head says why each is set aside): a `drc_real` of 0
  with something in `left_out` is not a clean board. A row graded before
  `drc_keepout` existed hides such copper: grade that arm again
  (`modal_sweep/regrade_arm.py`) before comparing. A baseline covering only some sets (e.g.
  `ab_dp250` = sets 6-11) reports on the sets it has. Boards whose **chain broke**
  are listed separately and are a release blocker — they can never show up as a
  DRC delta, because a broken chain has no final board to grade.

  `diff_pairs_coupled` measures COUPLED TRUNKS, not member-pad connectivity
  (#602): a pair whose terminals were peeled to the single-ended follow-up is
  counted as coupled by design. To assert that a diff-pair stage left no open
  member pads, gate on **`diff_pairs_member_incomplete`** (route_diff's own
  member audit, `member_incomplete_pairs` in `JSON_SUMMARY`) — not on the
  coupled count, and not by grepping the `MEMBER AUDIT` lines out of the log.

### Running a wave that lasts hours

- **Detach it**: `nohup … &`, and verify it reparented to init
  (`ps -eo pid,ppid,etime,command | grep ab_wave_driver`). A foreground wave dies
  with the terminal or the agent session.
- **`caffeinate -s`** around the whole driver — a mid-wave sleep suspends every
  worker and corrupts the timing columns.
- **Attach a monitor** that greps for *both* progress and every failure shape;
  one that matches only the happy path is silent through a crashloop:
  `tail -f wave.log | grep -E --line-buffered
  "chain=BROKEN|NORESULT|ALL DONE|Traceback|Killed|MemoryError|PROGRESS"`.
- **Freeze the working tree for the whole wave.** Each replay runs the tools of
  the checkout it was started from as they stand *right now*; editing a
  routing module mid-wave means early boards ran different code than late ones,
  silently. Adding new files is safe. Two waves must therefore run sequentially.
- **Regrade the baseline — never diff against stored numbers.** Every grader here
  is under active development, so an old `summary.json` is a snapshot of code that
  no longer exists; re-grading an old wave's own copper has moved rows in both
  directions and once turned a real −24 into an apparent −72. `regrade` rewrites
  `summary.json` in place, so `cp summary.json summary_orig.json` first. If a
  regrade reproduces well under ~100 % of the stored rows, that table was never a
  usable baseline.
- **Wave dirs are write-once** (`ab_<what>_MMDD` + same-day `a`/`b`/`c`): re-running
  into an existing dir reads back the sibling `.kicad_pro` DRC floor and silently
  changes the routing — it looks like non-determinism but isn't.

## Making the unrouted twin of a routed board

A placement input must carry no routing: placement moves footprints, not
tracks, so every track would be left behind detached from its pad.
`place_pose.py` refuses a routed board unless given `--allow-routed`, and the
plan-pcb-placement skill's `make_unplaced.py` refuses one with exit 3. Routed
copper also records the original poses (on one corpus board, 301 of 569 pads
sat within 5 um of their own track endpoint). Strip it first:

```bash
python3 -X utf8 tests/stress/strip_copper_only.py <routed>.kicad_pcb <unrouted>.kicad_pcb
```

**Do NOT use `strip_routing.py` or `prep_set2.py` for this.** They are corpus
normalizers and they rewrite `Edge.Cuts`, so the twin would no longer share an
outline with the original it is compared against. `strip_copper_only.py`
drops routing output and nothing else: top-level `segment`, `arc` and `via`,
`filled_polygon` inside zones, TEARDROP zones (`(attr (teardrop ...))`, which
KiCad generates on every pad or via a track meets), `generated` forms (length-
tuning patterns, whose `base_line`/`origin`/`end` are the human track's
coordinates) none of whose members survives, and groups that lost every member
to those drops (#1164). Its summary line counts each kind. It leaves poses,
pads, ordinary zones (pours, keep-outs), stackup and outline untouched;
verified on castor_pollux, 14241 segments and 358 vias to zero with an
identical pose digest and identical bounds. The placement gates count a
teardrop zone as routed copper, so a board stripped by anything that keeps
them is refused the way a routed one is.

## Watching a long run

`tests/stress/run_watch.py` has two modes, both of which emit one stdout line
per event so they can be armed once and left alone:

```bash
python3 -X utf8 tests/stress/run_watch.py bugs   --workdir wk/<run>
python3 -X utf8 tests/stress/run_watch.py cheats --workdir wk/<run> \
    --done wk/<run>/DONE --report-done wk/<run>/REPORT_DONE --report-wait 5400
```

`bugs` reports new problems as they appear (tracebacks, refusals, rejected
laps, a `blocking` that went up) and runs until you stop it. `cheats` reports
the ways the run could report success without earning it: a scope narrowed to
the failing nets, a grader floor overridden, a waiver spent, a toolchain file
edited after the watch began. It counts only flags that were PASSED -- read
from a tool's `CMD:` banner line or from the `lever_argv` / `argv` of a JSONL
row -- never a flag merely mentioned in prose. It ends at a marker, not a
clock: `DONE` (the copper is frozen), then `REPORT_DONE`, where it audits
`REPORT.md` itself. `--report-done ''` ends it at `DONE`, which is what you
want when replaying over a finished run. `--report-wait` bounds how long the
last marker is waited for and changes only what is printed.

A tool that prints no `CMD:` banner is invisible to `cheats` unless it runs
through `tests/stress/tee_cmd.py`, which tees the output to
`logs/<label>.log` and appends one `cmd_timing.jsonl` row per invocation
carrying the argv, the exit code and the elapsed time:

```bash
python3 -X utf8 tests/stress/tee_cmd.py --workdir wk/<run> \
    route4 -- python3 -X utf8 py_router/route.py in.kicad_pcb out.kicad_pcb
```

Wait on `logs/<label>.done`, which appears exactly when the child exits and
holds its exit code. Nothing else is a completion signal.

**Reading it back is a script, not a watch subagent.** The end-of-run timing
audit — the step table, the stage subtotals, tool time vs total run time with
the difference reported as "time outside the tools", and the three longest steps
— is deterministic, so run it:

```bash
python3 -X utf8 py_router/cmd_timing.py wk/<run>          # markdown
python3 -X utf8 py_router/cmd_timing.py wk/<run> --json   # the same, as data
```

It reproduces run 24's hand-written audit to the digit and cannot get the sums
wrong, which a subagent doing arithmetic over 153 JSONL rows at the end of a run
demonstrably can: that audit's "16 of its 81 steps are the Pclose placement
close-out" is 21.

Labels bucket by PREFIX (`staging`, `fence`/`close` → close-out, then `P`/`L`/
`R`/`V`), case-sensitively. A run that labels its steps by another convention
lands in `other` and the report says so at the top rather than leaving an
unexplained zero.
