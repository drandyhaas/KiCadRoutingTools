---
name: sync-ipc-migration
description: Brings recent main-branch fixes onto the ipc-migration branch via a guided git merge, resolving conflicts so the code really works under the kipy/IPC plugin (KiCad 10) instead of the old SWIG interface. Use whenever ipc-migration needs to catch up with main.
---

# Sync ipc-migration with main

`ipc-migration` is a structural port of the plugin from the SWIG `pcbnew`
interface to the IPC API (kipy / KiCad 10). It is **not** a simple feature
branch — files were renamed, deleted, and added during the port, so main's
commits often touch code that looks different (or no longer exists) on
ipc-migration. The goal of this skill: apply main's recent fixes to
ipc-migration **without reintroducing SWIG-era code paths**, and verify the
result actually works under IPC.

**Never alter `main`.** All work happens on `ipc-migration`. Do not push
unless the user explicitly asks.

## Know the port's shape (what differs structurally)

These are the load-bearing differences between the branches. When a conflict
or auto-merge touches one of them, think IPC, not SWIG:

- **Renamed:** `kicad_routing_plugin/swig_gui.py` → `routing_dialog.py`.
- **Deleted on ipc-migration:** `kicad_routing_plugin/action_plugin.py`,
  `board_swaps.py`, `deps_check.py`, and root `__init__.py`'s SWIG entry.
- **Added on ipc-migration:** `kicad_ipc_adapter.py`, `kicad_routing_plugin/ipc_entry.py`,
  `ipc_settings_store.py`, `plugin.json`, `requirements.txt`.
- **Rewritten for IPC:** board mutations go through the IPC adapter
  (`apply_routing_results`, kipy commits) instead of `import pcbnew` /
  `from .board_swaps import apply_swaps_to_board`.
- **metadata.json** on ipc-migration carries main's SWIG entries AND, beside
  them, the IPC build's entry per version (`"runtime": "ipc"`,
  `"kicad_version": "11.0"`, zip `...-<ver>-ipc.zip`): one package, two
  builds (main is the SWIG build for KiCad 9 and 10).

Run this first to re-orient (the set of renamed/deleted files may grow):

```bash
git fetch --all
git checkout ipc-migration
git log --oneline ipc-migration..main          # main fixes not yet ported
git diff --stat main ipc-migration             # structural divergence
```

## Step 1: Guided merge (preferred over cherry-pick)

A 3-way merge handles the renames/deletions far better than cherry-picking,
and matches this branch's history ("Merge main into ipc-migration: ...").

```bash
git merge --no-commit --no-ff main
```

Inspect every conflict AND spot-check the auto-merges (auto-merge can take
main's SWIG version of a file wholesale). `git diff --name-only --diff-filter=U`
lists conflicts; `git diff main:<file> <file>` shows what an auto-merge produced
vs main.

## Step 2: Resolve per file-class

**Conflict resolution rules — apply the _intent_ of main's change, keep IPC plumbing:**

- **metadata.json** — take main's SWIG entries as main has them (a new
  release's entry, `kicad_version_max`), and keep the branch's IPC entries
  (`runtime: ipc`, `kicad_version: 11.0`, `status`); add the IPC entry for a
  new VERSION, its `download_url` ending `KiCadRoutingTools-<ver>-ipc.zip`.
  The version number stays in lock-step with `main` and `VERSION` (do not
  invent a new version). `python3 tests/test_pcm_ipc_entry.py` checks the pair.
- **VERSION** — keep it equal to main's value (shared across both branches).
- **package_pcm.py / install_plugin.py** — take main's packaging improvements.
  Main's denylist packaging (ship the whole repo tree minus `ROOT_EXCLUDE`) is a
  *strict improvement* for IPC: the old allowlist would drop IPC-only files like
  `plugin.json`; the denylist ships them automatically. Before accepting, confirm
  ipc-migration had no bespoke packaging logic worth preserving
  (`git diff ipc-migration:package_pcm.py main:package_pcm.py`). Keep the
  `.claude/` skills and `CLAUDE.md` in installs.
- **GUI files** (`differential_gui.py`, `fanout_gui.py`, `planes_gui.py`,
  `routing_dialog.py`) — port main's *UI intent* (button labels, new buttons,
  layout tweaks) but **never** reintroduce `import pcbnew`,
  `from .swig_gui ...`, or `from .board_swaps ...`. Keep the IPC handlers
  (`_apply_results_to_board` via the IPC adapter, `_on_cancel_or_close`).
  Close buttons use `self.GetTopLevelParent().EndModal(wx.ID_CANCEL)` — that
  wx pattern is identical on both branches, so it ports as-is.
- **docs/, README.md, .claude/skills/** — take main's content additions
  (branch-agnostic). New skills on main are simply added.
- **The deleted SWIG builder region of `py_router/kicad_parser.py`** — keep
  the deletion (take the IPC side of every hunk there), then port each change
  main made to the pcbnew builder into the kipy builder: a new Pad/PCBData
  field "set by BOTH parse paths" needs its kipy read too (`git diff <base>
  main -- py_router/kicad_parser.py`, look at `build_pcb_data_from_board`).

### Auto-merge traps (a clean auto-merge is not a correct one)

Each of these merged without a conflict and broke the IPC plugin silently,
most behind an `except` that swallowed the error. Check every sync:

- **An engine signature main changed.** For each engine function whose
  signature changed in `git diff <base> main -- py_router/`, grep its callers
  in `kicad_ipc_adapter.py` and `kicad_routing_plugin/`. A new REQUIRED
  argument the adapter does not pass is a TypeError inside a guarded block
  (the plane cleanup ran nowhere until it was found).
- **A net-class lookup without `pcb_data`.** On IPC
  `_get_netclass_parameters(name, pcb_data)` reads classes off `pcb_data`
  and answers None without it; main's twin takes no `pcb_data`.
  `grep -n "_get_netclass_parameters('Default')" kicad_routing_plugin/` must
  find every call passing it, or an unticked run routes at the 0.25 fallback.
- **A live-board read in merged code.** `pcbnew.GetBoard()`,
  `GetDesignSettings()`, `m_*` attributes, `live_declared_rules(board)`: kipy
  has none of these. The IPC twin of a live design-setting read is the
  project file the steps wrote (`fix_kicad_drc_settings.project_rules`).
- **A changed return shape.** A merged caller unpacking more values than the
  IPC function returns raises after the work is done (the diff tab's apply
  once returned two values to a three-value unpack).
- **A refill main does.** KiCad fills nothing on a commit (its preference is
  off as it ships): where main calls `refill_all_zones(board)` the step's apply
  here ends with `kicad_ipc_adapter.refill_pours(board)`, once, after the last
  commit.
- **An answer nobody reads.** kicad-python's `update_items` / `create_items`
  hide each item KiCad refused: go through the commit (`_Commit`), or
  `update_items_checked` / `create_items_checked`.
- **Rules written into the project file.** KiCad keeps the ones it loaded and
  writes them over the file at the next save: whatever writes the open board's
  `.kicad_pro` reads it before (`read_rules`) and hands over what it changed
  after (`set_live_rules`). (The other way, what the user changed and has not
  saved comes with every read of the open board: `take_live_rules`.) A record main puts on its live board
  (`tool_records.set_live_board_namespace`, `update_live_namespace`) goes there
  by `keep_live_records` once it is in the file.
- **Two functions with main's name and this branch's body.**
  `ui_thread.copy_live_board` (the open board with its rules beside it, for
  KiCad's own tools) asks KiCad for the copy over its API and never needs the
  UI thread; `kicad_parser.refresh_from_board` (the board read again whole
  before each step) runs over the kipy build. Take a new caller of main's as it
  is, and a change of main's body into the twin. A field main's pcbnew build
  gains is `None` here until the kipy one reads it, and
  `tests/gui_parity/test_live_board_is_its_file.py` names it: it holds the open
  board against its file, field by field, in the api-server lane.

### What KiCad 11 does with an item (measured on 11.0.0-rc1)

- A **pad** is updated only with its footprint named as the message's
  container (`update_items_checked` does it); sent like a track it is refused.
- A part changes **side** by `Board.flip_items`, and the object it returns is
  the one to place; the footprint's `layer` alone leaves the pads on the front.
  In a commit of its own (`flip_footprints`): one Undo of a commit that flips
  and places a part leaves it on the other side.
- A **footprint** sent back keeps everything but its texts' angles, which the
  saved file then has at the part's own rotation: KiCad's fault, so send a
  footprint only where it moves, never to change a pad.
- Each new item takes about a **millisecond**; kicad-python waits two seconds
  for an answer unless told otherwise (`connect()` tells it).
- A **saved copy** gets the board's `.kicad_dru` beside it, and where one lies
  there already the whole save fails (`make_way_for_rules`). The items of a
  saved file stand in an order of KiCad's own.
- A **teardrop** no pad or via asks for is gone after a refill.
- Every KiCad 11 program that starts, `kicad-cli version` too, deletes a
  plugin's Python environment made by a Python older than 3.11, which is what
  KiCad makes with macOS' own: the plugin's children look for the
  environments elsewhere (`ipc_entry.hide_plugins_from_kicad_cli`).
- `kicad-cli api-server` answers as the window does for all of this, so
  `probe` a new kind of change there first.

## Step 3: Verify it really works under IPC

```bash
# No leftover conflict markers (ignore ==== separator lines inside docs):
git grep -nE '^(<<<<<<<|>>>>>>>)' -- .

# No SWIG code paths reintroduced into the merged plugin files:
git grep -n 'import pcbnew\|from .swig_gui\|from .board_swaps' -- kicad_routing_plugin/

# Changed Python still compiles (syntax-only; wx/kipy need not be installed):
python3 -m py_compile install_plugin.py package_pcm.py kicad_routing_plugin/*.py

# metadata.json carries the IPC build's entry beside main's (and, with a
# KiCad 11 install, validates against its PCM schemas):
python3 tests/test_pcm_ipc_entry.py

# main was NOT altered, and is now fully contained in ipc-migration:
#   (NOT `git rev-parse --short main origin/main` -- with two revisions that
#    exits 128 "Needed a single revision" and reads as a failed check.)
test "$(git rev-parse main)" = "$(git rev-parse origin/main)" \
    && echo "main untouched" || echo "MAIN MOVED -- investigate"
git log --oneline ipc-migration..main         # must be empty
```

If anything regressed, look at the IPC adapter usage in `routing_dialog.py`
for the correct pattern to mirror.

### Against KiCad 11 itself

```bash
# the gates on a real headless KiCad 11, under a Python that also has KiCad 10's pcbnew (KiCad 10's Python with wx and
# kicad-python in a venv): the gates that build their board with pcbnew are SKIPPED under any other
python3 tests/gui_parity/run_api_server_lane.py --kicad-cli <KiCad 11>/kicad-cli --python <that python> --log-dir DIR
```

The lane has no window. What only the window shows (the package's environment,
Undo, the project file KiCad rewrites at every saved copy) needs KiCad 11's PCB editor with the plugin installed from
its zip, a home of its own (`KICAD_CONFIG_HOME`, `KICAD_DOCUMENTS_HOME`,
`KICAD_CACHE_HOME`) and its first questions answered: KiCad serves no API
while its start wizard is up.

### Run the full suite ON MODAL, not on the laptop

```bash
# From the ipc-migration worktree. ~16 min across 50 containers, against
# ~40 min of one laptop -- and you can keep editing while it runs.
modal run tests/stress/modal_suite/run_all_modal.py

# BEFORE the merge is committed, ship the WORKING TREE instead of a clean
# checkout of HEAD (the image otherwise tests the pre-merge branch and comes
# back green on work it never saw). Stamps the provenance `+dirty`.
KICAD_SWEEP_DIRTY=1 modal run tests/stress/modal_suite/run_all_modal.py

# One family while iterating on a red:
modal run tests/stress/modal_suite/run_all_modal.py --filters "726 943"
```

`run_all.py --shard I/N` does the splitting, so a local run and the fan-out
cover the SAME set. Three things decide whether the result can be trusted, and
the third is specific to THIS branch:

- **The verdict is each shard's own exit code, never the parsed counts.** A
  container that OOMs prints no summary line at all, so a driver deciding on
  counts reads that silence as zero failures. A shard that never reported
  fails the run and is named.
- **When a cloud run fails tests that pass locally, suspect the IMAGE before
  the code.** The first full run on main reported 15 such failures and not one
  was a code defect (missing git index, missing Pillow/pytest, wrong Python).
  See the table in `tests/README.md`.
- **The cloud image has NO KiCad, and on ipc-migration that is the half that
  matters.** Every pcbnew/wx test self-skips (exit 77) into its own bucket and
  is NOT a pass, and `tests/gui_parity/` is not collected by `run_all` at all
  -- which is exactly where this branch's differences from main live. A green
  Modal run therefore says nothing about the port. Finish with a LOCAL pass
  under KiCad's python (see the note in CLAUDE.md about
  `ApplePersistenceIgnoreState` if a wx gate appears to hang):

  ```bash
  python3 tests/gui_parity/test_settings_roundtrip.py
  python3 tests/gui_parity/test_714_mirror_pcbnew_parity.py
  python3 tests/gui_parity/test_fanout_rotated_gui.py
  python3 tests/gui_parity/test_gui_engine_parity.py
  python3 tests/gui_parity/test_gui_livechain_rp2350.py
  ```

  And sweep the whole directory for gates that die on an import rather than
  run -- a sync brings new ones from main every time, and an ImportError exits
  the same way a real failure does:

  ```bash
  python3 tests/gui_parity/run_gui_parity.py     # 0 PASS, 77 SKIP, else FAIL
  ```

  **A red gate is not necessarily the merge's.** Nothing runs
  `tests/gui_parity/` on main either, so before blaming the merge, run the
  same gate (main's version) on a clean main checkout. A gate red on both is
  main's, and is fixed on main and merged, not patched here.

  **Main's new SWIG gates** (`from kicad_routing_plugin import swig_gui`,
  `pcbnew.LoadBoard`, live `GetDesignSettings`) die on import here. Port each
  to `tests/gui_parity/fake_ipc_board.py` (live-board reads become `.kicad_pro`
  reads), keep its arms and assertions, and give each port a negative control
  (patch the guarded line, see it fail, restore byte for byte). Several new
  gates are independent jobs: hand them to parallel subagents in this worktree,
  each owning its own files and editing no plugin code (a gate that finds a
  plugin bug stops and reports it). A pcbnew-only arm of a `tests/test_*.py`
  unit test skips by name, saying where the IPC front gets that value.

  A gate whose SWIG half the port removed must be made to REFUSE BY NAME and
  exit 77, saying where the coverage went and which arm is not covered -- never
  left to die on an import, and never deleted silently.

## Step 4: Commit (do not push)

Commit the merge with a message summarizing which fixes were ported and how IPC
plumbing was preserved, which gates were ported or refused, and the test
results. Leave pushing to the user unless they ask. End the commit message
with the attribution lines the session gives for commits.
