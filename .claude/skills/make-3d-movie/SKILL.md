---
name: make-3d-movie
description: Makes the 3D movie of a board being placed, and with a recorded routing chain or a placement run's own judge_chain.txt routed (movie3d/make_movie.py). It prepares the board the way plan-pcb-placement does (fixed parts locked, the rest piled, intent, groups), finds on the web the 3D models of parts the installed KiCad library lacks so they are drawn as parts rather than boxes, then makes the movie. This is the one way to make the 3D movie. Use it to make or remake a 3D placement or flow movie, or to fill in a board's missing 3D models.
---

# Make a 3D movie

Invocation: `/make-3d-movie <board.kicad_pcb> [--route BOARD:SET |
--route-chain judge_chain.txt] [--seed N] [groups.json] [intent.json]`.
- `--route` films the whole flow: the seeds placed, the judged ones
  fast-routed, the best one routed in full. BOARD:SET names the
  stress-corpus board whose recorded chain routes it, as its name and
  set number.
- `--route-chain` films the same flow, routed with a placement run's own
  chain: its `judge_chain.txt` (the `judge_seeds.py --chain` file that
  `/plan-pcb-placement` §3.7 writes). The seeds are routed and judged as
  judge_seeds routes and judges them, so the movie picks the seed that run
  kept. Use it for a board a `/plan-pcb-placement` run placed. Pass one of
  `--route` and `--route-chain`, not both.
- Either way the routes are routed afresh by that chain: the full route
  in the movie is the chain's route of the best seed, NOT the route a
  `/plan-pcb-routing` run shipped. To film a routing run itself, use
  `py_router/route_movie.py RUNDIR --final <the kept board>` (2D); for an
  Autorouter run, give it the output board.
- `--seed` picks the seed of a placement-only movie (default 0). A kept
  seed is filmed with its start (Step 4).
- A given groups or intent file is used in place of writing one.

`movie3d/README.md` says what the movie shows and how it is made.

## Step 1: Setup

From the repo root, check:
- `movie3d/node_modules` exists. If not, run `cd movie3d && npm ci`.
- `node` and `ffmpeg` are on PATH, and KiCad 10's `kicad-cli` is installed.
- If the render later fails for want of a browser, run
  `npx playwright-core install chromium-headless-shell` from `movie3d/`, or
  pass `--browser` a Chrome or Chromium executable.

Work in `wk/<run>/`, named after the board. Copy every board with
`python3 -X utf8 py_router/copy_board.py <src> <dst>`, never a bare `cp`.

## Step 2: Prepare the board as plan-pcb-placement does

The movie places the board with `place_simple`, as `/plan-pcb-placement`
does, so prepare it the same way. Read that skill
(`.claude/skills/plan-pcb-placement/SKILL.md`) and do these sections of it:

- **§2, reading the board:** `board_brief`, `board_context`, and its two
  references (`part-roles.md`, `placement-lessons.md`). Its questions to the
  user about EMC limits are for a real placement; a movie can skip them.
- **§3.1, place and lock the fixed parts:**
  - the connectors at the edge, the switches and buttons the enclosure
    reaches, the module headers, the mounting holes and fiducials;
  - take their poses from the input when it is a believable layout.

  This is what keeps the mounting holes in their corners and the connectors
  and switches on their edges in the movie. A part left unlocked is
  re-placed like any other.
- **Then pile every other part off the board**, so the movie starts from the
  piles and nothing starts where the input had it:

  ```bash
  python3 -X utf8 .claude/skills/plan-pcb-placement/scripts/make_unplaced.py \
      wk/<run>/locked.kicad_pcb wk/<run>/fixed.kicad_pcb --keep-locked
  ```
- **§3.2 to §3.5:** the intent (on the pile, as §3.2 says), the groups, the
  connector check, and the datasheet layouts.

You end with `wk/<run>/fixed.kicad_pcb`, `wk/<run>/intent.json` and
`wk/<run>/groups.json`.

## Step 3: Find the missing 3D models

A part whose model the installed library lacks is drawn as a box in its
group's colour. A model the board file itself carries (`kicad-embed://NAME`,
with NAME in the board's or the footprint's embedded files) is drawn from the
board, is never listed and is never replaced by a recorded answer; a
`kicad-embed://` reference to a file the board does not carry is listed like
any other. List those models:

```bash
python3 movie3d/find_models.py missing wk/<run>/fixed.kicad_pcb
```

It prints JSON:
- `board`: what identifies the project (file name, title, company,
  comments, footprint library nicknames).
- `library_root`: where KiCad's 3D library is installed.
- `missing`: one entry per model. A part whose footprint names no model
  at all is listed too, keyed `fp-` and its footprint's name: find a model
  of that part the same way. Each entry has:
  - its `key`;
  - the path(s) the footprint names (`referenced_as`);
  - the parts that use it (reference, value, footprint, description, pad
    count, face);
  - `library_near`: installed files whose names are close to it;
  - `library_folders`: the installed folders a comparable model is likely in;
  - `does_not_fit`: a file that was tried for it and what is wrong with it.
    Find another one.
- `not_found_before`: models recorded as not found earlier, left out.
  `--retry` puts them back.

For each model, take the first of these that exists. Search the web with
WebSearch and WebFetch, and the installed library with `ls`:

1. **The exact file the footprint names.** The same file name counts; a
   `.step` and a `.wrl` of one name are equally good.
   - A `${KIPRJMOD}/...` path is the board's own project. Find its repository
     from `board`: the title, a company or copyright comment, and a footprint
     library nickname that is not KiCad's own. The model is in the
     repository's `*.3dshapes` folder.
   - A `${KISYS3DMOD}/...` or `${KICADn_3DMODEL_DIR}/...` path is KiCad's
     library, at https://gitlab.com/kicad/libraries/kicad-packages3D. Check
     master and its release tags (`9.0.0`, `8.0.0`, `7.0.0`, `6.0.0`: tags,
     not `9.0`-style branch names, which do not exist there) for models since
     removed or renamed. A raw file is
     `https://gitlab.com/kicad/libraries/kicad-packages3D/-/raw/<tag>/<Lib>.3dshapes/<file>`.
   - When a `library_near` file is the same model under a new name (KiCad
     renamed `SW_CuK_JS202011CQN...` to `SW_CK_JS202011CQN...`), use it.
2. **The manufacturer's model of the exact part**, found from the value, the
   part number or the description. Only one that downloads without a login or
   a payment. Give it a try or two: many vendor sites refuse a fetch.
3. **A comparable model in the installed KiCad library.** List the
   `library_folders` under `library_root` (`ls`), or browse the others
   there. Take the model of the same kind of part with the same pin count,
   pitch and body size: the nearest slide switch for a slide switch, the same
   header in another colour, a receptacle of the same type. File names say
   most of it. Record it with `library ... --match equivalent`.

Give each model a few tries. Record each answer:

```bash
python3 movie3d/find_models.py add KEY URL --match exact --source "<repository or site>"
python3 movie3d/find_models.py library KEY PATH --match equivalent --note "<why it fits>"
python3 movie3d/find_models.py none KEY --note "<what you tried>"
```

- **`add`** downloads the file and checks it:
  - https only, at most 40 MB;
  - a zip is read in memory and only its model taken;
  - the file is kept only if it really is a STEP or VRML model;
  - a VRML `Switch` is rewritten as the `Group` of the choice it shows, since
    kicad-cli's GLB export cannot read one and then draws every part as a box.

  A refusal prints the reason. "An HTML page" means you gave a page, not the
  file: give its raw-file URL. If one candidate is refused, try the next.
- **`library`** records an installed file.
- **`none`** keeps the model out of later lists.

A footprint that names two models needs only one: once one is recorded, the
other is no longer listed. Run `missing` again to see what is left.

The models live in `movie3d/cache/found/` (gitignored). Never commit them:
they carry their sources' licences.

## Step 4: Make the movie

Placement only:

```bash
python3 -X utf8 movie3d/make_movie.py wk/<run>/fixed.kicad_pcb wk/<run>/placed.kicad_pcb \
    --groups wk/<run>/groups.json --intent wk/<run>/intent.json --seed 0
```

A seed kept from a placement run is filmed with its start: pass that run's
`--scattered`/`--clustered`/`--anchored` counts (none, for a default run),
or its start list, `--clustered-seeds N` or `--anchored-seeds N` (the run's
`s<N>.json` records its `"start"`). make_movie turns the counts into those
lists and prints `make_movie: filming seed N from a ... start`; check that it
names the kept seed's start, or the film is another placement.

With `--route BOARD:SET`, add it to that command. Every argument other than
make_movie's own is passed to `place_simple`. The movie goes to
`wk/<run>/placed_3d.mp4`, with stills beside it. A small board takes a
minute or two; `--route` takes longer.

For a board a `/plan-pcb-placement` run placed, route the flow with that
run's own chain instead, with that run's `fixed.kicad_pcb`, `groups.json`,
`intent.json` and seed counts:

```bash
python3 -X utf8 movie3d/make_movie.py wk/<run>/fixed.kicad_pcb wk/<run>/placed.kicad_pcb \
    --groups wk/<run>/groups.json --intent wk/<run>/intent.json \
    --route-chain wk/<run>/judge_chain.txt --jobs 2
```

Run it from the repo root: the chain's commands run from the current folder,
as judge_seeds runs them. Its fast routes run route.py / route_diff.py at
`--quick 2`, and the best seed's full route without `--quick`. Each route is
scored by quick_score and the seeds ranked by `quick_score.judge_key`. The
routes go to `wk/<run>/placed_work/` under judge_seeds' names: `s<S>_route/`,
`s<S>_fast.score.json`, `s<S>_full_route/` and `s<S>_full.score.json`. Check
that the `place_movie: the best fast route is seed N` line names the seed the
run kept.

## Step 5: Check it

- **The `record:` line** says how many parts are drawn from models, which
  fell back to a box, and which are drawn from a model you recorded. A model that is
  not the board's own file is turned and set down to fit its part by the tool
  itself, whatever its axes; `a file that could stand in for its model does not
  fit` names the parts it fits no way, because it is another part's model.
  Replace it (`add` another URL, or `none`) and make the movie again.
- **`record: the board's own model does not stand on its pads`** names parts
  drawn as the board has them: right for a connector that hangs over the edge,
  a mistake of the board's for a chip.
- **Every part, close up.** Enlarge each part in a still or a frame from two
  sides: it stands upright, on its pads, its legs toward them. A part lying on
  its side is a fault to mend, not to ship.
- **The stills** beside the movie:
  - `_start.png`: every part lies in the piles beside the board. Its
    caption counts the fixed parts, and they fly to their places first.
  - `_final.png`: the mounting holes, connectors and switches are where
    Step 2 locked them, and the key lists them as "fixed (see-through)".
  - `_bottom.png`: the board turned over.

## Step 6: Report

Report:
- the movie's path and length;
- what was locked;
- each model found: its key, where it came from, and whether it is exact or
  equivalent;
- the parts still drawn as boxes, and why.
