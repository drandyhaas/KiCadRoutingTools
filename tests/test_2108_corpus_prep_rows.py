#!/usr/bin/env python3
"""#2108: every corpus source a fetcher downloads has a prep row.

`fetch_setN.py` downloads every entry of `manifest_setN.json`; `prep_setN.sh`
strips only the sources its MAP / NAMES array names. A manifest entry with no
row was downloaded and then never looked at: prep printed neither MISS nor
FAIL, the recorded chain had no input board, and `build_corpus.py` called it a
failed fetch or a vanished upstream. The generator `assemble_corpus.py`
dropped the row silently, because it builds the MAP from each entry's
`short_name` and skipped an entry without one.

Repository files only (no KiCad, no network):

  A. every source of every prep-driven manifest is taken by exactly one row,
     and every row takes exactly one source (prep keeps the first match, so
     an ambiguous fragment is a gap too) -- named by set and file;
  B. every recorded chain `corpus_chains/<set>/<board>` has a row named
     <board> in `prep_<set>.sh`. A row with no recorded chain is fine (a set
     may record chains for some of its boards only);
  C. the parse read something: one prep script per manifest, each through
     `run_utils.evidence` with its array found, and at least 625 rows in all,
     so a parser that finds nothing is a broken test and not "no gaps";
  D. `assemble_corpus.py` REFUSES, naming the entry and writing nothing, when
     a pre-existing manifest entry has no `short_name`; the control with the
     name present regenerates a MAP holding both rows;
  E. `build_corpus.py` says "no prep row" for a chain whose board no row
     names, and "no source board" for one whose source is not on disk;
  F. every row of `corpus_rules.json` is a board of its set, its address that
     of the board's own source with the other ending, none twice, and says
     which rules the file holds;
  G. `--rules` puts such a file beside a board that has none and leaves one
     that is there; what an address does not have is said, not written.

Run with:  python3 tests/test_2108_corpus_prep_rows.py
"""
import json
import os
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_utils import check, evidence  # noqa: E402

STRESS = HERE / "stress"
sys.path.insert(0, str(STRESS))
import build_corpus  # noqa: E402

RUN_ALL_FAST_OK = True

#: Rows over every prep script when this test was written; fewer means the
#: parser lost rows, not that the recipe shrank by design.
MIN_ROWS = 625

FAILS = []


def _sets():
    return sorted(p.stem[len("prep_"):] for p in STRESS.glob("prep_set*.sh"))


def _recipe(s):
    evidence(str(STRESS / f"prep_{s}.sh"), "prep script")
    r = build_corpus.prep_recipe(s)
    if r is None:
        raise AssertionError(f"BROKEN TEST: no MAP/NAMES array parsed from "
                             f"prep_{s}.sh")
    return r


def test_every_source_has_one_row():
    total = 0
    for s in _sets():
        kind, rows, _src = _recipe(s)
        total += len(rows)
        man = STRESS / f"manifest_{s}.json"
        evidence(str(man), "manifest")
        files = [Path(e["file"]).name for e in json.loads(man.read_text())]
        for f in files:
            took = [n for n, frag in rows.items()
                    if build_corpus.row_takes(kind, n, frag, f)]
            if len(took) != 1:
                FAILS.append(f"A: {s}: source {f} is taken by {len(took)} prep "
                             f"row(s) {took} -- expected exactly one")
        for n, frag in rows.items():
            hit = [f for f in files if build_corpus.row_takes(kind, n, frag, f)]
            if len(hit) != 1:
                FAILS.append(f"A: {s}: prep row {n!r} takes {len(hit)} manifest "
                             f"source(s) {hit} -- expected exactly one")
    if total < MIN_ROWS:
        FAILS.append(f"C: parsed {total} prep rows over {len(_sets())} scripts, "
                     f"expected at least {MIN_ROWS} -- a prep script lost rows, "
                     f"or this parser did")


def test_every_chain_has_a_row():
    n_chains = 0
    for set_dir in sorted(p for p in build_corpus.CHAINS.iterdir() if p.is_dir()):
        s = set_dir.name
        if not (STRESS / f"prep_{s}.sh").exists():
            FAILS.append(f"B: {s} has recorded chains but no prep_{s}.sh")
            continue
        _kind, rows, _src = _recipe(s)
        for b in sorted(p.name for p in set_dir.iterdir() if p.is_dir()):
            n_chains += 1
            if b not in rows:
                FAILS.append(f"B: recorded chain {s}/{b} has no row in prep_{s}.sh")
    if n_chains == 0:
        FAILS.append("B: BROKEN TEST -- no recorded chains found")


def test_one_prep_per_manifest():
    preps = set(_sets())
    mans = {p.stem[len("manifest_"):] for p in STRESS.glob("manifest_set*.json")}
    if not mans or preps != mans:
        FAILS.append(f"C: prep scripts and manifests differ: prep only "
                     f"{sorted(preps - mans)}, manifest only {sorted(mans - preps)}"
                     + ("" if mans else " (BROKEN TEST: no manifests found)"))


def _stage_assemble(tmp, with_short_name):
    """assemble_corpus.py in a scratch tree: it writes beside itself and into
    STRESS_DIR, so neither may be the repository."""
    tests_dir = tmp / "stress_tests"
    corpus = tmp / "corpus"
    tests_dir.mkdir()
    (corpus / "sources/candidates").mkdir(parents=True)
    shutil.copy(STRESS / "assemble_corpus.py", tests_dir)
    old = {"set": "setz", "repo": "a/old", "file": "a__old_board.kicad_pcb",
           "raw_url": "", "github_url": ""}
    if with_short_name:
        old["short_name"] = "old_board"
    (tests_dir / "manifest_setz.json").write_text(json.dumps([old], indent=2))
    src = corpus / "sources/candidates/new.kicad_pcb"
    src.write_text("(kicad_pcb)\n")
    (corpus / "sources/candidates/curation.json").write_text(json.dumps([{
        "set": "setz", "name": "new_board", "slug": "b__new_board",
        "src": str(src), "raw_url": "", "repo": "b/new", "path": "new.kicad_pcb",
        "github_url": "", "layers": 2, "footprints": 1, "routable_nets": 1,
        "tier": "easy", "note": "",
    }]))
    env = dict(os.environ, STRESS_DIR=str(corpus))
    return tests_dir, corpus, env


def test_assemble_refuses_nameless_entry():
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        tests_dir, corpus, env = _stage_assemble(tmp, with_short_name=False)
        before = (tests_dir / "manifest_setz.json").read_text()
        r = check([sys.executable, tests_dir / "assemble_corpus.py"],
                  refuse="REFUSED", code=2, env=env)
        out = r.stdout + r.stderr
        if "setz: a__old_board.kicad_pcb" not in out:
            FAILS.append(f"D: the refusal does not name the entry:\n{out}")
        if (tests_dir / "manifest_setz.json").read_text() != before:
            FAILS.append("D: the refusal rewrote the manifest")
        if (tests_dir / "prep_setz.sh").exists() or (corpus / "sources/github_setz").exists():
            FAILS.append("D: the refusal wrote a prep script or staged a source")

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        tests_dir, _corpus, env = _stage_assemble(tmp, with_short_name=True)
        check([sys.executable, tests_dir / "assemble_corpus.py"], accept=True, env=env)
        prep = Path(evidence(str(tests_dir / "prep_setz.sh"), "regenerated prep"))
        text = prep.read_text()
        for row in ('"old_board|a__old_board"', '"new_board|b__new_board"'):
            if row not in text:
                FAILS.append(f"D: control: regenerated MAP lacks {row}")


def test_build_corpus_names_the_stage():
    with tempfile.TemporaryDirectory() as td:
        stress = Path(td)
        # A chain whose board no prep row names.
        why = build_corpus.why_no_input("set4", "no_such_board", stress)
        if not why.startswith("no prep row"):
            FAILS.append(f"E: a board with no prep row reads {why!r}")
        # A row whose source never arrived.
        kind, rows, src = _recipe("set4")
        board = sorted(rows)[0]
        why = build_corpus.why_no_input("set4", board, stress)
        if not why.startswith("no source board"):
            FAILS.append(f"E: a row with no source on disk reads {why!r}")
        # The source arrived; prep made nothing of it.
        files = [Path(e["file"]).name for e in
                 json.loads((STRESS / "manifest_set4.json").read_text())]
        f = next(f for f in files if build_corpus.row_takes(kind, board, rows[board], f))
        (stress / src).mkdir(parents=True)
        (stress / src / f).write_text("(kicad_pcb)\n")
        why = build_corpus.why_no_input("set4", board, stress)
        if "prep produced no board" not in why:
            FAILS.append(f"E: a fetched source prep left out reads {why!r}")


def test_rules_files_are_the_sources_own():
    rows = json.loads(Path(evidence(str(build_corpus.RULES), "list of rules files")).read_text())
    names = [(r["set"], r["board"]) for r in rows]
    if len(rows) < 39 or len(set(names)) != len(names):
        FAILS.append(f"F: {len(rows)} rows, {len(set(names))} boards")
    for r in rows:
        kind, prep, _src = _recipe(r["set"])
        man = json.loads((STRESS / f"manifest_{r['set']}.json").read_text())
        src = [e["raw_url"] for e in man if r["board"] in prep
               and build_corpus.row_takes(kind, r["board"], prep[r["board"]], Path(e["file"]).name)]
        if [u[:-len(".kicad_pcb")] + ".kicad_dru" for u in src] != [r["url"]] or not r["rules"]:
            FAILS.append(f"F: {r['set']}/{r['board']}: {r['url']} with {r['rules']}, its source {src}")


def test_rules_files_put_beside_the_boards():
    was = build_corpus.RULES
    with tempfile.TemporaryDirectory() as td:
        stress = Path(td)
        (stress / "boards_unrouted_setz").mkdir()
        for b in ("none", "has", "gone"):
            (stress / f"boards_unrouted_setz/{b}.kicad_pcb").write_text("(kicad_pcb)\n")
        (stress / "boards_unrouted_setz/has.kicad_dru").write_text("mine\n")
        (stress / "up.kicad_dru").write_text("(version 1)\n")
        up = (stress / "up.kicad_dru").as_uri()
        build_corpus.RULES = stress / "rules.json"
        build_corpus.RULES.write_text(json.dumps([
            {"set": s, "board": b, "url": u, "rules": {}} for s, b, u in (
                ("setz", "none", up), ("setz", "has", up), ("setz", "gone", up + "x"), ("setz", "no_board", up), ("sety", "none", up))]))
        try:
            got, missed = build_corpus.fetch_rules(["setz"], stress)
        finally:
            build_corpus.RULES = was
        there = {p.stem: p.read_text() for p in (stress / "boards_unrouted_setz").glob("*.kicad_dru")}
        if got != ["setz/none"] or [b for b, _why in missed] != ["setz/has", "setz/gone"] or there != {
                "none": "(version 1)\n", "has": "mine\n"}:
            FAILS.append(f"G: got {got}, not {missed}, there {there}")


def run():
    test_every_source_has_one_row()
    test_every_chain_has_a_row()
    test_one_prep_per_manifest()
    for t in (test_assemble_refuses_nameless_entry, test_build_corpus_names_the_stage,
              test_rules_files_are_the_sources_own, test_rules_files_put_beside_the_boards):
        try:
            t()
        except AssertionError as e:
            FAILS.append(f"{t.__name__}: {e}")
    if FAILS:
        for f in FAILS:
            print(f"  FAIL  {f}")
        print(f"\n{len(FAILS)} check(s) FAILED")
        return False
    print(f"PASS  #2108 every manifest source and recorded chain of "
          f"{len(_sets())} sets has its prep row; assemble_corpus refuses a "
          f"nameless entry; build_corpus names the stage")
    return True


if __name__ == "__main__":
    sys.exit(0 if run() else 1)
