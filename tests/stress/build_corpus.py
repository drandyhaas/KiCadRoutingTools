#!/usr/bin/env python3
"""Build the stress-test corpus in STRESS_DIR from the recipes in this repo, so
anyone can run the corpus A/B (#1918).

    python3 tests/stress/build_corpus.py                      # sets 1-28
    python3 tests/stress/build_corpus.py --sets set10,set11   # some sets
    python3 tests/stress/build_corpus.py --chains-only        # boards already prepped

For each set it runs the set's own tracked recipe -- `fetch_setN.py` to
download the source boards listed in `manifest_setN.json` from their upstream
repos, then `prep_setN.sh` to strip them into `boards_unrouted_<set>/` --
and then
installs the recorded routing chains from `tests/stress/corpus_chains/<set>/
<board>/` into `runs_<set>/<board>/`, where `cloud_replay_sets.py` and
`ab_replay_grade.py` look for them.

The boards are NOT redistributed: they are fetched from their authors' repos.
So the corpus you build is close to the maintainer's but not identical to it:
an upstream repo may have changed or disappeared since the chains were
recorded, a different KiCad writes a slightly different prepped board, and
every prep gives the board fresh random uuids. Compare two arms you ran
yourself on ONE corpus (a control at the base commit and your branch), never
your numbers against someone else's.

A chain is installed only when its input board was produced; the boards whose
input is missing are listed at the end, each with the stage that left it out
(no prep row, no source fetched, or prep made nothing of the source), and are
simply absent from the corpus.
Prep needs KiCad's bundled python (`--kicad-python`, else $KICAD_PYTHON, else
the platform's KiCad install, as `py_router/kicad_locate.py` finds it).
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
CHAINS = HERE / "corpus_chains"
DEFAULT_SETS = [f"set{i}" for i in range(1, 29)]
SIBLINGS = (".kicad_pcb", ".kicad_pro", ".kicad_dru", ".kicad_prl")


def expand_sets(spec: str) -> list:
    out = []
    for part in spec.split(","):
        part = part.strip()
        m = re.fullmatch(r"set(\d+)-set(\d+)", part)
        if m:
            out += [f"set{i}" for i in range(int(m.group(1)), int(m.group(2)) + 1)]
        elif part:
            out.append(part)
    return out


def kicad_python(explicit):
    """The first candidate interpreter that can import pcbnew."""
    if explicit:
        return explicit
    sys.path.insert(0, str(REPO / "py_router"))
    from kicad_locate import kicad_python_candidates
    for cand in kicad_python_candidates(this_interpreter=sys.executable):
        if os.path.exists(cand) and subprocess.run(
                [cand, "-c", "import pcbnew"], capture_output=True).returncode == 0:
            return cand
    return None


def run(cmd, env, label):
    print(f"  $ {' '.join(str(c) for c in cmd)}", flush=True)
    r = subprocess.run([str(c) for c in cmd], env=env, cwd=str(HERE))
    if r.returncode != 0:
        print(f"  WARNING: {label} exited {r.returncode} (boards it did not produce are skipped)")


def fetch_and_prep(s, env):
    fetch, prep = HERE / f"fetch_{s}.py", HERE / f"prep_{s}.sh"
    if not fetch.exists() or not prep.exists():
        print(f"  {s}: no fetch_{s}.py / prep_{s}.sh in the repo -- skipped")
        return
    run([sys.executable, fetch.name], env, f"fetch {s}")
    run(["bash", prep.name], env, f"prep {s}")


def chain_input(manifest: Path, stress: Path):
    """The unrouted input board a chain starts from, mapped into `stress`."""
    m = re.search(r"(/\S*?/boards_unrouted_[^/\s'\"]+/[^/\s'\"]+\.kicad_pcb)", manifest.read_text())
    if not m:
        return None
    p = Path(m.group(1))
    return stress / p.parent.name / p.name


def prep_recipe(s):
    """What `prep_<s>.sh` preps: (kind, rows, source dir under STRESS_DIR).

    `kind` is the script's array: MAP (rows `name|fragment`, some with a third
    field; the source is the `*.kicad_pcb` whose name contains the fragment)
    or NAMES (the source is `<name>.kicad_pcb`). `rows` maps each board name
    to its fragment (None for NAMES). None when the script is absent or holds
    neither array.
    """
    prep = HERE / f"prep_{s}.sh"
    if not prep.exists():
        return None
    text = prep.read_text(encoding="utf-8")
    m = re.search(r"^(MAP|NAMES)=\(\n(.*?)^\)", text, re.S | re.M)
    if not m:
        return None
    kind, body = m.groups()
    rows = {}
    for line in body.splitlines():
        line = line.strip()
        if line.startswith('"'):
            fields = line.strip('"').split("|")  # name|fragment[|dest dir]
            rows[fields[0]] = fields[1] if kind == "MAP" else None
    src = re.search(r'^SRC="\$STRESS/([^"]+)"', text, re.M)
    return kind, rows, (src.group(1) if src else None)


def row_takes(kind, name, frag, filename):
    """Does the prep row (`name`, `frag`) take the source file `filename`?"""
    if not filename.endswith(".kicad_pcb"):
        return False
    return filename == f"{name}.kicad_pcb" if kind == "NAMES" else frag in filename


def why_no_input(s, board, stress):
    """Why the chain `s/board` has no input board: which stage left it out.

    A board no prep row names is a gap in the recipe (#2108), not a failed
    fetch or a vanished upstream; tell the two apart from what is on disk.
    """
    recipe = prep_recipe(s)
    if recipe is None:
        return "fetch or prep failed, or the upstream repo is gone"
    kind, rows, src = recipe
    if board not in rows:
        return f"no prep row: prep_{s}.sh has no row for {board!r}"
    if src and (stress / src).is_dir() and any(
            row_takes(kind, board, rows[board], f.name) for f in (stress / src).iterdir()):
        return "the source was fetched but prep produced no board"
    return "no source board: the fetch failed or the upstream repo is gone"


def install_chains(s, stress):
    src_set = CHAINS / s
    if not src_set.is_dir():
        print(f"  {s}: no recorded chains in {src_set.relative_to(REPO)}")
        return [], []
    installed, missing = [], []
    for bdir in sorted(p for p in src_set.iterdir() if p.is_dir()):
        man = bdir / "redo_commands.sh"
        board = bdir.name
        inp = chain_input(man, stress) or stress / f"boards_unrouted_{s}" / f"{board}.kicad_pcb"
        if not inp.exists():
            missing.append((f"{s}/{board}", why_no_input(s, inp.stem, stress)))
            continue
        dst = stress / f"runs_{s}" / board
        dst.mkdir(parents=True, exist_ok=True)
        for f in bdir.iterdir():
            shutil.copy2(f, dst / f.name)
        # A chain that starts from a copy of its input inside the run dir
        # (`route_planes.py <board>.kicad_pcb ...`) gets that copy, siblings too.
        if re.search(rf"(?<![/\w]){re.escape(board)}\.kicad_pcb\b", man.read_text()):
            for ext in SIBLINGS:
                sib = inp.with_suffix(ext)
                if sib.exists():
                    shutil.copy2(sib, dst / f"{board}{ext}")
        installed.append(f"{s}/{board}")
    return installed, missing


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--sets", default=",".join(DEFAULT_SETS),
                    help="comma list, ranges allowed (set1-set28,set29)")
    ap.add_argument("--stress-dir", default=os.environ.get(
        "STRESS_DIR", str(Path.home() / "Documents/kicad_stress_test")))
    ap.add_argument("--kicad-python", default=None)
    ap.add_argument("--chains-only", action="store_true",
                    help="skip fetch and prep; only install the chains")
    args = ap.parse_args()

    sets = expand_sets(args.sets)
    stress = Path(args.stress_dir).expanduser()
    stress.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, STRESS_DIR=str(stress))
    kpy = None
    if not args.chains_only:
        kpy = kicad_python(args.kicad_python)
        if not kpy:
            sys.exit("no KiCad python found: pass --kicad-python or set KICAD_PYTHON")
        env["KICAD_PYTHON"] = kpy
        print(f"STRESS_DIR={stress}\nKiCad python: {kpy}")

    all_in, all_miss = [], []
    for s in sets:
        print(f"== {s}", flush=True)
        if not args.chains_only:
            fetch_and_prep(s, env)
        got, miss = install_chains(s, stress)
        print(f"  {s}: {len(got)} chain(s) installed, {len(miss)} without an input board")
        all_in += got
        all_miss += miss
    print(f"\n{len(all_in)} boards ready in {stress}")
    if all_miss:
        print(f"{len(all_miss)} recorded chain(s) have no input board and are left out:")
        for b, why in all_miss:
            print(f"  {b}  -- {why}")


if __name__ == "__main__":
    main()
