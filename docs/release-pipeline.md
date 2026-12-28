# Release Pipeline

This document describes how a new version of KiCad Routing Tools is built, published on GitHub, and submitted to the official KiCad Plugin and Content Manager (PCM) repository.

The release is made by one command, `release_build.py`, on the maintainer's machine, together with `.github/workflows/release.yml` at GitHub: **the machine that makes the release builds the routers for its own platform, GitHub builds the others.** GitHub can be short of machines of one kind for hours, and ends a build that got none for a quarter of an hour (v0.25.3: no Mac to be had), where a Mac builds both of the Macs' routers in a minute. A maintainer's job is:

1. Go through the four checks before a release: the plugin does what the command line does, the obstacle map keeps its counts, the documentation and the movies say and show what the programs do.
2. Bump the version.
3. Commit it.
4. Run `release_build.py --release --go`: it builds, tags, pushes, waits for GitHub's routers, packs and publishes.
5. Submit / update the PCM metadata via a merge request to `gitlab.com/kicad/addons/metadata`.

---

## Components involved

| File | Purpose |
|---|---|
| `VERSION` | Source of truth for the project version (e.g. `0.15.5`). |
| `metadata.json` | KiCad PCM package manifest at repo root, one `versions[]` entry per release. CI patches the new entry's `download_*` fields after building. |
| `check_release_version.py` | Fails fast when `VERSION`, `metadata.json` and the tag disagree; with `--tag`, also the CLI/GUI parity gate. Run before tagging, and as CI's first job. |
| `release_build.py` | Makes the release: builds the routers for the platform it runs on, names them in the tag, takes the others from GitHub, packs all four and publishes. |
| `package_pcm.py` | Builds one PCM-compatible zip per version, bundling all 4 prebuilt Rust binaries. |
| `update_metadata.py` | Patches `metadata.json` with sha256 / sizes from `package_pcm.py`'s sidecar. |
| `.github/workflows/release.yml` | CI: builds the Rust binaries that the tag's maker does not. For a tag that names none it builds all four, runs `package_pcm.py` and publishes the GitHub Release. |
| `__init__.py` (root) | `_resolve_rust_binary()` picks the right platform binary at plugin startup. |
| `kicad_routing_plugin/deps_check.py` | First-launch wx dialog that pip-installs missing or too-old Python deps (read from `requirements.txt`) into KiCad's Python. |

CI runs the two packaging scripts. By hand, with the four binaries of a release in a folder:

```bash
python3 package_pcm.py --binary-dir artifacts [--version 0.15.5] [--out-dir dist]
python3 update_metadata.py --sidecar dist/KiCadRoutingTools-0.15.5.zip.meta.json \
    --repo drandyhaas/KiCadRoutingTools [--metadata metadata.json]
```

---

## Versioning rules

- **`VERSION`**: 2- or 3-part dotted decimal, e.g. `0.15.5`. The KiCad PCM regex `^\d{1,4}(\.\d{1,4}(\.\d{1,6})?)?$` rejects 4-part versions.
- **`rust_router/Cargo.toml`**: bumped only when the Rust crate itself changes; the release that ships the change sets `VERSION` and `metadata.json` to the same version (the release triple). Python-only releases keep the crate version and bump only `VERSION`'s patch, so `VERSION` can lead `Cargo.toml`: such a release republishes the current crate's binaries, which still match its `Cargo.toml`. The table in `rust_router/README.md` lists which crate each recent release carries.
- Git tag must be `v<VERSION>`, e.g. `v0.15.5`.

---

## Adding a Python dependency

`requirements.txt` at the repo root is the **single source of truth** for the plugin's Python dependencies, and its `>=` floors are enforced: `startup_checks.requirement_floors()` reads them, and a package older than its floor counts as missing. It's consumed by three things:

1. `install_plugin.py` — pip-installs everything into KiCad's Python during manual install.
2. `kicad_routing_plugin/deps_check.py` — parses it at plugin startup, checks each package imports and is new enough, and offers a wx pip-install dialog for anything missing or too old (the PCM install path skips pip otherwise).
3. The routing CLIs (`route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py`) — `py_router/startup_checks.py` stops them with an install message when a package in `ROUTING_PACKAGES` is missing or too old.

The dependency tables live in `py_router/startup_checks.py`, shared by the CLI gate and the plugin. To add a dependency:

1. Append it to `requirements.txt` with a floor (e.g. `mypkg>=1.2`).
2. If its import name differs from its pip name (Pillow imports as `PIL`), add it to `IMPORT_TESTS` and `VERSION_MODULES`; otherwise the check runs `import <pip name>`. `IMPORT_TESTS` can also name a submodule the code uses, which catches a broken compiled install better than a bare import (the existing `scipy` and `shapely` entries do).
3. If routing needs it, add it to `ROUTING_PACKAGES`, which the CLI gate checks. If the plugin can run without it, add it to `OPTIONAL_PACKAGES` in `deps_check.py` with the feature it turns off (as Pillow is). If only standalone scripts use it and it must never load inside KiCad's process, add it to `CLI_ONLY_PACKAGES` instead (as ortools is: its Windows DLLs clash with KiCad's, #1937); the script's own gate checks it.

You do **not** need to update `metadata.json` — Python deps live entirely outside the PCM manifest.

## Cutting a release

### 1. Confirm CLI/GUI parity

The CLI scripts and the `kicad_routing_plugin/` GUI call the same routing
engine, but a new engine parameter, results-data key, writer argument, or
changed default has to be threaded through **both** the argparse layer and
every GUI call site (and file-text `parse_kicad_pcb` fixes must be mirrored in
`build_pcb_data_from_board`). A release must not ship an engine fix the GUI
silently drops. Audit every commit since the last-confirmed SHA:

```bash
LAST=$(awk 'NR==1 {print $1}' .gui-parity-checked)   # the first token is the audited SHA
git log --oneline $LAST..HEAD
git diff $LAST..HEAD -- py_router/route.py py_router/route_diff.py py_router/route_planes.py \
    py_router/repair_planes.py py_router/bga_fanout.py py_placer/place_fanout_clearance.py \
    py_placer/placement/ py_router/single_ended_routing.py py_router/layer_swap_optimization.py \
    py_router/stub_layer_switching.py py_router/obstacle_map.py py_router/kicad_parser.py
git diff $LAST..HEAD -- kicad_routing_plugin/
```

For each new engine parameter / results key / writer arg / changed default,
confirm the matching `kicad_routing_plugin/` call site was updated (see the
parity rules in `CLAUDE.md`). Fix any gap and commit it, then update
`.gui-parity-checked` to the new HEAD (SHA + date + outcome) and commit that.

Run the window gates in the installed KiCad, and in the oldest and the newest
KiCad 10 as well (about 25 minutes each; [how to get
them](../tests/gui_parity/README.md)):

```bash
python3 tests/gui_parity/run_gui_parity.py
python3 tests/gui_parity/run_gui_parity.py --kicad ~/kicad/10.0.0/KiCad.app
python3 tests/gui_parity/run_gui_parity.py --kicad ~/kicad/10.0.9/KiCad.app
```

A call that one version lacks fails there and nowhere else. Apply once died in
every KiCad before 10.0.6 while all gates passed in 10.0.6.

`check_release_version.py --tag vX.Y.Z` (step 5) **fails** when any file under
`py_router/` or `kicad_routing_plugin/` changed after the SHA recorded in
`.gui-parity-checked`, so this audit is mandatory. Commits touching only other
paths (docs, tests, the marker itself) do not trip it; `--skip-parity-check`
turns the failure into a warning. Run it locally: CI's `validate` job checks
out only the tagged commit, so it cannot diff against the recorded SHA and
skips the parity half with a warning.

### 2. Confirm obstacle ref-count integrity

The working obstacle map is reference-counted. When a net's cache entry is
replaced while its footprint is still added to the map, the old object's cells
are stranded there and the next `prepare()` subtracts the *new* footprint
instead -- driving shared cells below their true refcount, so real copper stops
blocking and a later net routes straight through it. That ships as foreign
Via<->Seg DRC violations on a board that graded clean.

Run the audit on a board that actually reproduces, and read the REAL counts:

```bash
python3 tests/release/check_obstacle_balance.py --self-test   # gate logic, ms
python3 tests/release/check_obstacle_balance.py               # the real run, ~6 min
```

It is **self-contained**: it routes `kicad_files/glasgow_revC.kicad_pcb` and its
`.kicad_pro` sibling, both in this repo, so it runs on a fresh clone with no
stress corpus. (`--manifest <redo_commands.sh>` replays a recorded corpus run
instead, for comparison.) The board is byte-identical to the corpus's
`boards_unrouted_set1/glasgow_revC.kicad_pcb`; the chain is the recorded
`runs_set1/glasgow_revC` manifest verbatim, duplicated route step included --
that step re-reads the sibling `.kicad_pro` floor and changes the routing, so
it is load-bearing, not redundant.

It enforces four invariants and records two more:

| | invariant | |
|---|---|---|
| A | hard ref-counted maps return to base | ENFORCED |
| B | no unbalanced cache OBJECT | ENFORCED |
| C | no cells unaccounted for by any net cache | ENFORCED |
| D | raw add/remove op deltas cancel | RECORDED, not enforced |
| E | map CONTENT matches the board (#806) | RECORDED here, not enforced |
| F | a multipoint tap pass leaves no per-route state on its map | ENFORCED |

**F covers what A-D cannot see.** They follow the working map alone and count
only ref-counted cells, while Phase 3 routes each multipoint net on a per-net
clone, and a tap pass's own search state -- free vias, terminal allowed-cell
rects, source/target overrides -- lives in plain sets that no cache object
carries and that `restore_obstacles_inplace` empties on the working map before
the end-of-run audit looks. With the ledger armed, `route_multipoint_taps`
checks every call on whatever map it was handed (the ledger's SCAFFOLD WATCH)
and prints a `SCAFFOLD LEAK` line for each one that left state behind; F fails
on any.

**Do not substitute a faster board.** Measured 2026-08-29: `splitflap_driver`
(8 s) reports every invariant BALANCED with the fix *disabled*, so a gate
pointed at it passes no matter what. `glasgow_revC` reproduces -- an unbalanced
cache object and 30510/23699/22244 cells unaccounted, alongside 7 DRC
violations. The ~6 minute cost is why this is a release gate rather than a
`run_all` test.

**E** recomputes every cached net from the board and queries the map cell by
cell, which catches an entry computed before its net was routed and never
refreshed (A-C see it as balanced). `tests/test_806_diff_pair_working_map.py`
enforces it at zero on route_diff's pre-sync line; the end-of-run line is only
recorded here, because route.py's post-passes legitimately move copper after
the last map consumer ran.

**D is a separate pre-existing leak**, recorded so it stays a change detector
instead of folklore: `add_segments_list @ phase3_routing.py:try_phase3_ripup`
is unbalanced with the stub-debris trim OFF too, and *larger* there
(+19529 cells vs +11326). Enforcing it today would fail every release for a bug
this gate did not find. When it is fixed, promote it to ENFORCED.

The `.kicad_pro` is required, not decoration: it carries `min_hole_to_hole
0.25`, the rule the violating via pair breaks. Routing without it resolves a
looser floor from the stock netclass (#441).

A chain step that exits non-zero **aborts and prints the reason** rather than
grading a partial log, and a log with no audit output reports `BROKEN GATE`
rather than passing -- a check that dies before it checks anything must not
read as a satisfied guard. `--manifest` replays rewrite the recorded paths into
a workdir and abort if any still point at the recorded run (replaying
unrewritten overwrites the corpus board -- measured, it cost 7 intermediate
boards of a graded run).

### 3. The documentation says what the programs do

First what a program can find:

```bash
python3 -X utf8 tests/release/check_docs.py --self-test   # it finds each kind of fault, a second
python3 -X utf8 tests/release/check_docs.py               # the documentation, under a minute
```

It reads every markdown file but the historical ones and prints one line for each
name in it that the code does not know (an option, a default, a file, an environment
variable, a function), for each option or tool of the code that no document names, for
each dead link, and for each tool or page missing from the tables of `README.md` and
`docs/README.md`. Mend each finding, or write the exception with its reason into the
script. It exits 0 when nothing is left.

Then what only a reader can find: whether the sentences are true. Go through what has
changed since the last release,

```bash
git log --oneline $(git describe --tags --abbrev=0)..HEAD
```

and ask of each new tool, option, step, setting and changed default:

- Does a user find it where they would look: `README.md` for what the project can do, the
  guide of the feature for how to use it, `--help` and the tooltip for the option?
- Is what is said there true? Run the command, read what it prints, compare the numbers.
- Is it said once? Text that described the old behaviour may stand on another page.
- Do the `/plan-pcb-routing` skill and `autoroute.py` still do the same
  (`tests/test_skill_and_autoroute_same.py`, `CLAUDE.md`)?

### 4. The movies show what the programs do

```bash
python3 -X utf8 tests/release/check_movies.py --self-test   # its own logic, a second
python3 -X utf8 tests/release/check_movies.py               # the four movies, about five minutes
```

It makes each movie with today's programs, of runs on small boards of the repository,
and holds it against the run's own record and boards: every step shown, in order, with
what it is for; the last frame the shipped board's copper; the counts in the captions
the run's. A step, tool or stage the programs gained fails it until the movie knows it.
Exit 1 is a fault. Exit 3 is no pass: the line names what this machine lacks (node with
`npm ci` in `movie3d/`, ffmpeg, ortools, KiCad's 3D models). `--only bus 3d` makes some;
`--workdir DIR` keeps them in a new folder.

Then watch each film from start to end:

- Would a stranger understand every caption, and can it be read in time?
- Does the picture jump, or does something hide what is spoken of?
- In 3D, do the parts stand on their pads?
- Is what changed most since the last release to be seen?

Hear one with `--sound`.

### 5. Bump and edit metadata

```bash
# Edit:
#   VERSION                                  -> new x.y.z
#   metadata.json                            -> append a versions[] entry for x.y.z (copy the last one),
#                                               download_url .../releases/download/vx.y.z/KiCadRoutingTools-x.y.z.zip
#                                               (sha/sizes stay zero; CI patches them)
#   rust_router/Cargo.toml (only if Rust changed -- then x.y.z is the crate version too)
#   rust_router/README.md  (only if Rust changed: Version History entry, current version, release note)
```

Then verify the bump is consistent **before** tagging — this is the same check
CI runs first, so catch a half-bumped `VERSION`/`metadata.json` here instead of
~10 minutes into the release build:

```bash
python3 check_release_version.py --tag v0.15.5
```

It must print `OK:`. (A `VERSION`-only bump that forgets `metadata.json` is the
exact mistake that failed the v0.17.0 release.)

### 6. Commit, then make the release

```bash
git add -u
git commit -m "v0.15.5: <short summary>"
python3 release_build.py --release -m "<short summary>"        # builds, and says what it would push
python3 release_build.py --release -m "<short summary>" --go   # does it
```

What it does, in this order, and where it stopped it goes on when you run it again:

1. It asks `check_release_version.py --tag`, and that nothing is left uncommitted.
2. **It builds this machine's routers** from a clean copy of the commit, into `dist/routers`: on a Mac both of the
   Macs' (Apple and Intel processor), on Windows its own, on Linux its own where docker is there, for it has to be built in
   the manylinux container to load on older systems. Each is checked: it loads here and says its version, it asks for no
   newer macOS or glibc than we promise, and it names no folder of this machine.
3. It tags the commit, with a line in the tag's message that names those routers, and pushes main and the tag together.
4. The tag starts `.github/workflows/release.yml`. Its first job reads that line and leaves those routers out, and with
   them the packing and publishing. The script waits for the others and fetches them.
5. It packs all four with `package_pcm.py`, patches the sha256 and the sizes into `metadata.json` with
   `update_metadata.py`, both in a clean copy of the tag, and publishes the release with the four routers, the zip and
   the `metadata.json`.
6. It downloads the package as a user would and compares it with its metadata.

On a machine that builds none of them (a Linux without docker) the tag names none, and GitHub builds all four, packs and
publishes by itself; the script waits for that.

**When a build at GitHub fails**, or gets no machine, the script ends and names the run. Look at it, start again what
failed, and run the script once more:

```bash
gh run view <number>
gh run rerun <number> --failed
```

The routers alone, to try them: `python3 release_build.py --binaries`. The files go into `dist`, or where `--dist DIR`
says. (`--matrix`, with `--tag`, is what the workflow asks: the routers that are left to build.)

The workflow's jobs: **`validate`** (the version check, and what is left to build), **`build`** (one for each router left,
about two minutes each; the four of them are `TARGETS` in `release_build.py`), and, for a tag that names no router,
**`package`** and **`release`**.

When it is done, the public Release URL is:

```
https://github.com/drandyhaas/KiCadRoutingTools/releases/tag/v<VERSION>
```

---

## Submitting to the KiCad PCM

The KiCad PCM repository at `gitlab.com/kicad/addons/repository` is **read-only**; it is generated from `gitlab.com/kicad/addons/metadata`. Submissions and updates go to the metadata repo as merge requests.

### One-time prerequisites

1. A GitLab account verified for shared runners (free tier requires identity verification before CI minutes work).
2. `glab` CLI installed and authenticated:

   ```bash
   brew install glab
   glab auth login --hostname gitlab.com   # pick Web auth
   ```

### First submission

1. **Download the patched `metadata.json`** from the GitHub Release:

   ```bash
   curl -fsSL -o /tmp/metadata.json \
     https://github.com/drandyhaas/KiCadRoutingTools/releases/download/v0.15.5/metadata.json
   ```

   It carries every `versions[]` entry of the repo's `metadata.json`, but only
   the release's own version has real `download_*` values; the others hold the
   placeholder zero sha256 and sizes. Delete them before submitting.

2. **Fork** `kicad/addons/metadata` (one time):

   ```bash
   glab api -X POST 'projects/kicad%2Faddons%2Fmetadata/fork'
   ```

3. **Clone the fork** and create a feature branch (do not commit to `main`; the validator pipeline rejects pushes to `main`):

   ```bash
   git clone https://gitlab.com/<your-user>/metadata.git /tmp/kicad-addons-fork
   cd /tmp/kicad-addons-fork
   git checkout -b add-com.github.drandyhaas.kicadroutingtools
   ```

4. **Drop in the package files** at `packages/<identifier>/`:

   ```bash
   mkdir -p packages/com.github.drandyhaas.kicadroutingtools
   cp /tmp/metadata.json   packages/com.github.drandyhaas.kicadroutingtools/metadata.json
   cp <KiCadRoutingTools>/kicad_routing_plugin/icon_64.png packages/com.github.drandyhaas.kicadroutingtools/icon.png
   ```

5. **Validate locally** (catches the same errors the upstream CI catches):

   ```bash
   git remote add target https://gitlab.com/kicad/addons/metadata.git
   git fetch -n target
   pip install jsonschema pillow munch requests tqdm

   export MERGE_BASE_SHA=$(git merge-base target/main HEAD)
   export DIFF_FILES=$(git diff --name-status "${MERGE_BASE_SHA}..HEAD")
   ./ci/validate.sh
   ```

   Both files should report `Validation passed`. If not, fix locally and re-run before pushing.

6. **Commit and push** to your fork:

   ```bash
   git add packages/com.github.drandyhaas.kicadroutingtools/
   git commit -m "Add com.github.drandyhaas.kicadroutingtools v0.15.5"
   git push -u origin add-com.github.drandyhaas.kicadroutingtools
   ```

7. **Open the merge request** against the upstream:

   ```bash
   glab mr create \
     --repo kicad/addons/metadata \
     --target-branch main \
     --source-branch add-com.github.drandyhaas.kicadroutingtools \
     --remove-source-branch \
     --title "Add com.github.drandyhaas.kicadroutingtools v0.15.5" \
     --description "..."
   ```

8. **Smoke-test the package** end-to-end before maintainers review. The successful `build` CI job on the MR exposes a temporary PCM repository URL. Find it with:

   ```bash
   PIPE_ID=<the head_pipeline id from the MR>
   BUILD_JOB=$(glab api projects/<your-fork-id>/pipelines/$PIPE_ID/jobs \
     | python3 -c "import sys,json; print([j['id'] for j in json.load(sys.stdin) if j['name']=='build'][0])")
   glab api projects/<your-fork-id>/jobs/$BUILD_JOB/trace | grep "Repository should be available"
   ```

   The URL looks like `https://gitlab.com/<you>/metadata/-/jobs/<id>/artifacts/raw/artifacts/repository.json`. Add it to KiCad: **Plugin Manager → Manage… → +**, paste the URL, install the package, and verify the plugin loads and works on Pcbnew.

A KiCad maintainer will then review. After it merges, expect up to one day for the package to appear in the public PCM catalogue (the public `kicad/addons/repository` is regenerated on a schedule).

### Updating an existing PCM submission (subsequent releases)

After the initial MR is merged, the metadata file `packages/com.github.drandyhaas.kicadroutingtools/metadata.json` already exists upstream. To add a new version:

1. Build and publish the new GitHub Release as above (steps 1–7 of *Cutting a release*).
2. In your `kicad-addons-fork` clone, pull upstream and create a new branch:

   ```bash
   git fetch target
   git checkout target/main
   git checkout -b update-kicadroutingtools-v0.15.6
   ```

3. **Append** the new version object to `versions[]` in `packages/com.github.drandyhaas.kicadroutingtools/metadata.json` (keep older entries — PCM history shows them). Take it from the release's `metadata.json`, whose other entries are placeholders.

4. Validate locally (`./ci/validate.sh`), commit, push, open MR — same as before.

---

## Common pitfalls

- **Duplicate `version` strings in `versions[]`** — PCM rejects two entries with the same version string regardless of their `platforms` arrays. Ship one zip per version that supports multiple platforms via runtime resolver, not one zip per platform.
- **Inner `metadata.json` with `download_*` fields** — the `metadata.json` *inside* the PCM zip must have exactly one version entry and no `download_*` fields. `package_pcm.py` strips these automatically; don't bypass it.
- **4-part `VERSION`** (e.g. `0.15.3.1`) — PCM regex rejects this. Use 3-part versions.
- **GitLab pipeline fails before any job runs** (status `failed`, no jobs, no `started_at`) — the GitLab account isn't identity-verified for shared compute yet. Try <https://gitlab.com/-/identity_verification>. After verifying, retrigger with a force-push (see next item).
- **MR widget keeps showing the old failed pipeline** — GitLab's MR `head_pipeline` only updates when a new `merge_request_event`-source pipeline runs. Manually creating a pipeline via `POST /projects/<id>/pipeline?ref=...` produces a `push`-source pipeline that does *not* update the MR widget. To get a fresh head_pipeline, force-push the same commit with a new timestamp:

  ```bash
  git commit --amend --no-edit --date=now
  git push --force-with-lease origin <branch>
  ```

- **`schema-v2.json` showing up in your commits** — the local validator overwrites this when running. Always `git checkout target/main -- schema-v2.json` (or stash it) before committing.
- **macOS x86_64 runners stuck queued** — `macos-13` runners are scarce. The workflow cross-compiles x86_64 from `macos-14` (arm64) instead.

---

## See also

- KiCad addon submission guide: <https://dev-docs.kicad.org/en/addons/>
- Upstream metadata repo: <https://gitlab.com/kicad/addons/metadata>
- PCM schema v1: <https://go.kicad.org/pcm/schemas/v1>
