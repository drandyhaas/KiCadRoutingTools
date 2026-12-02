#!/usr/bin/env python3
"""#2109: every corpus fetcher asks for the board's sibling .kicad_pro.

`tests/stress/fetch_set*.py` download each set's source boards from the URLs
in `manifest_set*.json`. A board fetched without its `.kicad_pro` is prepped
and replayed project-less, so every routing step resolves its DRC floor from
the STOCK netclass (#441) and the board's own classes and Board Setup
minimums take no part in the replay or its grade. Ten fetchers downloaded the
`.kicad_pcb` alone.

Read with `ast` (string constants in the code, not comments): no network,
no KiCad, repository files only.

  A. every fetcher holds the literal ".kicad_pro", named when one does not;
  B. a sibling a fetcher leaves out ON PURPOSE is listed here with its
     reason, so silence cannot pass for a decision -- and the control: set 2
     still asks for no ".kicad_dru" (its recorded set was built without one);
  C. the glob read one fetcher per manifest, so a glob matching nothing is a
     broken test and not a pass.

Run with:  python3 tests/test_2109_fetch_project_siblings.py
"""
import ast
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_utils import evidence  # noqa: E402

RUN_ALL_FAST_OK = True

STRESS = Path(__file__).resolve().parent / "stress"

#: Fetchers that leave a sibling out on purpose: (set, extension) -> reason.
#: The .kicad_dru: these recorded sets were built without one, and every
#: routing step reads it, so fetching it would change what gets routed.
_NO_DRU = "the recorded set was built without a .kicad_dru"
DELIBERATE_OMISSIONS = {
    (s, ".kicad_dru"): _NO_DRU
    for s in ("set2", "set3", "set4", "set5", "set6", "set7", "set8", "set9",
              "set10", "set1monster", "set2monster")
}

FAILS = []


def _literals(path):
    src = Path(evidence(str(path), "fetcher")).read_text(encoding="utf-8")
    return {n.value for n in ast.walk(ast.parse(src))
            if isinstance(n, ast.Constant) and isinstance(n.value, str)}


def _fetchers():
    return sorted(STRESS.glob("fetch_set*.py"))


def test_every_fetcher_asks_for_the_project():
    missing = [p.name for p in _fetchers() if ".kicad_pro" not in _literals(p)]
    if missing:
        FAILS.append(f"A: {len(missing)} fetcher(s) never ask for the sibling "
                     f".kicad_pro: {', '.join(missing)}")


def test_deliberate_omissions_hold():
    for (s, ext), reason in DELIBERATE_OMISSIONS.items():
        path = STRESS / f"fetch_{s}.py"
        if ext in _literals(path):
            FAILS.append(f"B: fetch_{s}.py now asks for {ext}, which this test "
                         f"records as left out on purpose ({reason}); update "
                         f"the record if that decision changed")


def test_glob_read_every_set():
    fetchers = {p.stem[len("fetch_"):] for p in _fetchers()}
    manifests = {p.stem[len("manifest_"):] for p in STRESS.glob("manifest_set*.json")}
    if not manifests:
        FAILS.append("C: BROKEN TEST -- no manifest_set*.json found under "
                     f"{STRESS}")
        return
    if fetchers != manifests:
        FAILS.append(f"C: fetchers and manifests differ: fetcher only "
                     f"{sorted(fetchers - manifests)}, manifest only "
                     f"{sorted(manifests - fetchers)}")


def run():
    test_every_fetcher_asks_for_the_project()
    test_deliberate_omissions_hold()
    test_glob_read_every_set()
    if FAILS:
        for f in FAILS:
            print(f"  FAIL  {f}")
        print(f"\n{len(FAILS)} check(s) FAILED")
        return False
    print(f"PASS  #2109 all {len(_fetchers())} corpus fetchers ask for the "
          f"sibling .kicad_pro; deliberate omissions hold")
    return True


if __name__ == "__main__":
    sys.exit(0 if run() else 1)
