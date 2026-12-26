#!/usr/bin/env python3
"""Replay a whole stress-test set into a fresh wave dir and grade it -- the A/B
harness on top of redo_stress_test.py (single-manifest replay).

`redo_stress_test.py` replays ONE board's recorded command manifest. This driver
replays every board in a set in parallel, then grades each board's *final* board
for DRC (at the route step's actual --clearance) and connectivity, and writes a
JSON summary. Run it once per code version ("wave") to A/B an engine change.

Two modes:

  # Grade one wave (the working tree decides which code runs):
  ab_replay_grade.py --set ~/Documents/kicad_stress_test/runs_set3 \
                     --out ~/Documents/kicad_stress_test/ab_run/old --label old

  # Compare two wave summaries:
  ab_replay_grade.py --compare .../old/summary.json .../new/summary.json

Typical A/B recipe (the engine change is uncommitted in the working tree):

  git stash push file1.py file2.py            # baseline = HEAD
  ab_replay_grade.py --set runs_set3 --out ab/old --label old
  git stash pop                               # candidate = HEAD + change
  ab_replay_grade.py --set runs_set3 --out ab/new --label new
  ab_replay_grade.py --compare ab/old/summary.json ab/new/summary.json

Notes / gotchas (see memory: rerun-stress-boards, grade-drc-at-routed-clearance):
- Manifests reference tools by ABSOLUTE repo path, so a replay always runs
  whatever is checked out -- the two waves MUST be sequential (shared git state),
  but boards WITHIN a wave run in parallel.
- A board whose chain breaks (e.g. a diff pair fails -> route_diff writes no
  output) reports chain_complete=False and is excluded from the DRC/conn
  comparison. Compare only counts boards complete in BOTH waves.
- DRC is graded at each board's own routed --clearance, parsed from its manifest.
"""
import argparse
import concurrent.futures
import json
import os
import platform
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for _gitver when run as a script
from _gitver import write_git_version, load_git_version, format_version

REPO = Path(__file__).resolve().parent.parent.parent  # tests/stress/ -> repo root


def route_clearance(manifest_txt, default="0.1"):
    """DRC must be graded at the routed clearance. A board may route different
    steps at different --clearance (e.g. a signal retry at 0.15 over a 0.1 base,
    plus planes at 0.1); grade at the MINIMUM so copper laid at the tightest
    clearance isn't phantom-flagged at a looser one (see grade-drc-at-routed-
    clearance: grading tigard at 0.15 vs its real 0.1 invents ~600 violations)."""
    # #530: the recorded manifests carry --clearance-ceiling on the routing
    # steps (the pre-#530 reading); either spelling names the routed floor.
    vals = [float(v) for v in re.findall(r"--clearance(?:-ceiling)?\s+(\d[\d.]*)", manifest_txt)]
    return str(min(vals)) if vals else default


def final_output_name(manifest_txt):
    """Final board = last .kicad_pcb token of the last non-check command.

    Output naming varies per board (<board>_stepN, <board>_signal, step1_signal,
    ...), so detect it from the manifest rather than globbing a fixed pattern.
    For route*.py the output is the 2nd positional and for fanout it is --output;
    in both, the LAST .kicad_pcb token on the line is the produced board.
    A check is the pruner's (`redo_stress_test.is_check_cmd`): a
    `check_join --keep-staged OUT` writes a board, so it is not one (#1637).
    """
    from redo_stress_test import is_check_cmd
    last = None
    for line in manifest_txt.splitlines():
        line = line.strip()
        words = [t.strip("'\"") for t in line.split()]
        if not line or line.startswith("#") or is_check_cmd(words):
            continue
        toks = [t for t in words if t.endswith(".kicad_pcb")]
        if toks:
            last = toks[-1]
    return os.path.basename(last) if last else None


def _drc_count(text):
    m = re.search(r"FAILED \((\d+) violations?\)", text) or re.search(r"FOUND (\d+) DRC VIOLATION", text)
    return int(m.group(1)) if m else 0  # no match == PASSED / clean


def _conn_count(text):
    m = re.search(r"Connectivity issues \((\d+)\)", text)
    return int(m.group(1)) if m else 0


def _offboard_count(text):
    """Nets check_connected names complete on the board with only pads OFF the
    outline missing (#291). It counts them neither as unrouted nor as a
    connectivity issue, so `nets_incomplete` leaves them out."""
    m = re.search(r"(\d+) net\(s\) complete on the board \(only pads OFF", text)
    return int(m.group(1)) if m else 0


def _bucket_count(text, phrase):
    """The count heading one of check_connected's unroutable-net lines."""
    m = re.search(r"(\d+) " + phrase, text)
    return int(m.group(1)) if m else 0


def _completion(text):
    """Routing completion from check_connected output: a net is complete if it is
    neither unrouted nor has a connectivity issue. Returns (total, incomplete, pct)
    or (None, None, None) if the net total can't be parsed.

    The total is `Checking N ... nets` PLUS the unrouted ones, and the two must be
    added or the denominator moves with the result. check_connected's "Checking N
    routed nets" counts only nets that ended up with copper -- its net selection is
    literally `(net_id in segments_by_net or net_id in vias_by_net) and net_id in
    pads_by_net`. A net an arm fails to route at all therefore has no copper, drops
    OUT of that count, and is then reported separately under "Unrouted nets (M)".

    Two consequences, both of which have already cost real analysis time:

    * The same board reports a DIFFERENT net total per arm, which reads as
      nondeterminism in a checker that is deterministic (butterstick: 310 / 314 /
      316 / 316 across four arms of an identical 16-step chain -- all of them 317
      once the unrouted nets are added back). An A/B that pairs boards on "same
      net total" then discards exactly the congested boards, because those are the
      ones with unrouted nets. On the #590 sets 1-10 wave that dropped 40 of 103
      boards, which carried ~85% of all the incompleteness.
    * The failing nets were subtracted from the numerator while being excluded
      from the denominator, so completion % was computed over the wrong base and
      the old `min(total, ...)` clamp existed only to stop that inconsistency from
      producing a negative percentage.

    Residual: a ONE-pad net counts in `Checking` when it happens to pick up copper
    (a plane tap) but never appears under "Unrouted nets", which grades nets of >=2
    pads. That leaves a rare +-1 that no arithmetic here can recover -- it needs a
    census emitted by check_connected itself.
    """
    tm = re.search(r"Checking (\d+) [\w ]*nets", text)
    if not tm:
        return None, None, None
    um = re.search(r"Unrouted nets \((\d+)\)", text)
    im = re.search(r"Connectivity issues \((\d+)\)", text)
    unrouted = int(um.group(1)) if um else 0
    total = int(tm.group(1)) + unrouted
    incomplete = unrouted + (int(im.group(1)) if im else 0)
    pct = round(100.0 * (total - incomplete) / total, 1) if total else None
    return total, incomplete, pct


def rescue_steps(manifest_txt):
    """How many route.py steps name SPECIFIC nets rather than a wildcard.

    A recorded chain often ends with a rescue: `route.py ... --nets '/CM4
    GPIO/GPIO22' '/CM4 GPIO/GPIO24' ...`, naming the nets that failed IN THE
    RUN BEING RECORDED, usually at a tighter clearance or width. That makes the
    board a biased A/B subject, and the bias runs one way -- against change:

      * the BASELINE replays the recorded run deterministically, so the rescue
        lands exactly on its failures and the board finishes clean;
      * any arm that routes differently fails a DIFFERENT net, which the frozen
        list never retries, so its failure ships while nets that are fine get
        retried.

    Nothing about that measures routing quality. In production the retry is
    authored AFTER seeing what failed; only in replay is it pinned to one arm's
    failure set. Measured on the #590 sweeps, boards that are nearly clean at
    baseline BECAUSE of such a rescue punish every arm (sets 11-20: +2..+8 per
    arm across 22 boards holding 2 baseline failures; sets 1-10: +3..+6), while
    congested boards keep showing real, arm-ordered differences.

    Consumers should report that cell separately rather than fold it into a
    verdict -- see rank_arms.py. 25% of the corpus carries one.
    """
    n = 0
    for line in manifest_txt.splitlines():
        if "route.py" not in line or "--help" in line:
            continue
        if "route_planes" in line or "route_diff" in line:
            continue
        m = re.search(r"--nets\s+(.*?)(?:--\w|$)", line)
        if not m:
            continue
        names = [a.strip("'\"") for a in m.group(1).split()]
        if names and not any(a == "*" for a in names):
            n += 1
    return n


def _tool_of(argv):
    """Tool name (basename of the first .py arg) for per-tool timing aggregation."""
    for a in argv:
        if a.endswith(".py"):
            return os.path.basename(a)
    return argv[-1] if argv else "?"


def host_info():
    """The machine a replay ran on: its CPU model and how many CPUs this process
    may use. CPU seconds are the cost metric that a busy shared host does not
    inflate the way it does wall time, but they still scale with the processor:
    two rows' CPU seconds compare only on the same model, and a cloud arm's
    containers land on mixed hosts. A model nothing reports is None."""
    model = None
    try:
        with open("/proc/cpuinfo") as fh:
            for ln in fh:
                if ln.lower().startswith("model name"):
                    model = ln.split(":", 1)[1].strip() or None
                    break
    except OSError:
        pass
    if model is None and sys.platform == "darwin":
        try:
            model = subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"], capture_output=True,
                                   text=True, timeout=10).stdout.strip() or None
        except (OSError, subprocess.SubprocessError):
            pass
    if model is None:
        model = platform.processor() or platform.machine() or None
    try:
        cpus = len(os.sched_getaffinity(0))
    except AttributeError:
        cpus = os.cpu_count()
    return {"cpu_model": model, "cpus": cpus}


def timing_fields(timings_path):
    """The replay's per-command timings (redo_stress_test --timings-out) as the
    row's fields: `steps` (each command's tool, wall seconds, CPU seconds where
    the platform measures them, peak RSS, rc), wall / CPU / peak RSS per tool
    (`time_by_tool`, `cpu_by_tool`, `peak_by_tool` -- a peak is the max, not a
    sum) and for the board, and on darwin the footprint peaks. A timings file
    with no CPU figure (Windows has no getrusage) gives no `cpu_by_tool` and
    a 0.0 `cpu_seconds`, as before."""
    steps, time_by_tool, cpu_by_tool, peak_by_tool = [], {}, {}, {}
    total_s = total_cpu = peak_board = peak_fp_board = 0.0
    peak_fp_by_tool = {}
    if os.path.exists(timings_path):
        for c in json.loads(Path(timings_path).read_text()).get("commands", []):
            tool = _tool_of(c.get("argv", []))
            sec = c.get("seconds", 0.0)
            cpu = c.get("cpu_seconds")
            pk = c.get("peak_rss_mb", 0.0)
            # peak_footprint_mb (darwin only): the authoritative memory number
            # RSS under-reports -- mimalloc-retained + IOAccelerator-tagged pages
            # (issue #419). Absent on non-darwin timings; treated as 0 then.
            fp = c.get("peak_footprint_mb", 0.0) or 0.0
            step = {"tool": tool, "seconds": sec, "peak_rss_mb": pk, "rc": c.get("returncode")}
            if cpu is not None:
                step["cpu_seconds"] = cpu
                cpu_by_tool[tool] = round(cpu_by_tool.get(tool, 0.0) + cpu, 3)
                total_cpu += cpu
            if fp:
                step["peak_footprint_mb"] = fp
            steps.append(step)
            time_by_tool[tool] = round(time_by_tool.get(tool, 0.0) + sec, 3)
            peak_by_tool[tool] = round(max(peak_by_tool.get(tool, 0.0), pk), 1)  # max, not sum
            if fp:
                peak_fp_by_tool[tool] = round(max(peak_fp_by_tool.get(tool, 0.0), fp), 1)
            total_s += sec
            peak_board = max(peak_board, pk)
            peak_fp_board = max(peak_fp_board, fp)
    out = {"total_seconds": round(total_s, 3), "cpu_seconds": round(total_cpu, 3),
           "peak_rss_mb": round(peak_board, 1),
           "time_by_tool": time_by_tool, "peak_by_tool": peak_by_tool, "steps": steps}
    if cpu_by_tool:
        out["cpu_by_tool"] = cpu_by_tool
    # Footprint (darwin) is the memory number that actually caught issue #419;
    # keep it additive so non-darwin records are unchanged.
    if peak_fp_board:
        out["peak_footprint_mb"] = round(peak_fp_board, 1)
        out["peak_footprint_by_tool"] = peak_fp_by_tool
    return out


#: What the replay itself measured (ab_replay_grade's run row, plus the fields
#: modal_app stamps on a cloud row). A regrade re-runs no command, so it keeps
#: these from the row it replaces rather than dropping them.
RUN_FIELDS = ("replay_rc", "total_seconds", "cpu_seconds", "total_iterations",
              "peak_rss_mb", "time_by_tool", "cpu_by_tool", "peak_by_tool", "steps",
              "host", "rescue_steps", "peak_footprint_mb", "peak_footprint_by_tool",
              "arm", "set", "git", "deps", "rc", "sweep_wall_s",
              "patched_defaults", "env_overrides", "artifacts")


def _diff_pair_stats(log_text):
    """Coupled diff-pair completion, from route_diff's JSON_SUMMARY lines in the
    replay log. route_diff classifies each pair as coupled (routed_diff_pairs),
    deferred-to-single-ended (single_ended_diff_pairs), or failed. Across multiple
    route_diff calls a pair's FINAL status wins (a retry can couple one that first
    failed). 'Completion' here = coupled / total pairs -- the rate of pairs actually
    routed as coupled diff pairs (single-ended fallback does NOT count). Returns
    None pct when the board has no diff pairs."""
    status = {}
    incomplete = set()
    for m in re.finditer(r"JSON_SUMMARY:\s*(\{.*\})", log_text):
        try:
            d = json.loads(m.group(1))
        except Exception:
            continue
        if "routed_diff_pairs" not in d:   # skip non-diff summaries (e.g. bga_fanout)
            continue
        for p in d.get("routed_diff_pairs", []):       status[p] = "coupled"
        for p in d.get("single_ended_diff_pairs", []): status[p] = "single_ended"
        for p in d.get("failed_diff_pairs", []):       status[p] = "failed"
        # #602: partial_diff_pairs was NOT consumed here, so "final status
        # wins" quietly failed for the one demotion that matters. A pair
        # reported coupled by call 1 and demoted to partial by a later call
        # kept its stale "coupled" -- the member-audit demotion route_diff had
        # already made was invisible to the very metric this computes.
        for p in d.get("partial_diff_pairs", []):      status[p] = "partial"
        # #1303: routed, but the shipped copper is not coupled. Its own
        # status: absent from routed_diff_pairs, it would otherwise drop out
        # of the total altogether.
        for p in d.get("uncoupled_diff_pairs", []):    status[p] = "uncoupled"
        # Pairs the audit found with disconnected member pads, in ANY bucket.
        for p in d.get("member_incomplete_pairs", []): incomplete.add(p)
        for p in d.get("routed_diff_pairs", []):
            if p not in d.get("member_incomplete_pairs", []):
                incomplete.discard(p)   # a later call closed it
    total = len(status)
    coupled = sum(1 for v in status.values() if v == "coupled")
    return {"diff_pairs_total": total,
            "diff_pairs_coupled": coupled,
            "diff_pairs_single_ended": sum(1 for v in status.values() if v == "single_ended"),
            "diff_pairs_failed": sum(1 for v in status.values() if v == "failed"),
            "diff_pairs_partial": sum(1 for v in status.values() if v == "partial"),
            "diff_pairs_uncoupled": sum(1 for v in status.values() if v == "uncoupled"),
            # Gate on this for "member pads actually connected" -- it is the
            # audit's verdict, not an inference from the coupled count.
            "diff_pairs_member_incomplete": len(incomplete),
            "diff_coupled_pct": round(100.0 * coupled / total, 1) if total else None}


def manifest_baseline(txt, *search_dirs):
    """Resolve the pristine UNROUTED input board = first .kicad_pcb token of the
    first real command. Manifests reference it either by ABSOLUTE path or by a
    bare relative name (e.g. `board0.kicad_pcb`); a relative/missing token is
    resolved against the board's source/output dirs so the #405 symmetric
    baseline subtraction actually fires. Without this, a relative baseline token
    silently fails os.path.exists() and kicad_preexisting stays 0, phantom-
    counting pre-existing edge/hole conditions as router-introduced (openstint:
    6 pre-existing edge items surfaced as kicad_only). Returns the resolved path
    (or the raw token, which grade() treats as an absent baseline)."""
    tok = None
    for line in txt.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        toks = [t.strip("'\"") for t in line.split()
                if t.strip("'\"").endswith(".kicad_pcb")]
        if toks:
            tok = toks[0]
            break
    if not tok:
        return None
    if os.path.exists(tok):
        return tok
    for d in search_dirs:
        cand = os.path.join(str(d), os.path.basename(tok))
        if os.path.exists(cand):
            return cand
    return tok


def lineage_scope_row(manifest, board=None):
    """The routable nets no step of the manifest's final lineage scopes
    (lineage_scope.compact: `unscoped`, `unscoped_input_copper`, `pour_only`,
    `unmodelled`). A net in `unscoped` is open on the final board because the
    CHAIN never asks for it -- one board shipped 34 such nets after #734 -- so
    it is reported beside the grade, never folded into a verdict. A failure
    to read it is recorded under `error`, not raised.

    It runs in a CHILD process: the board parser and the net expansion print,
    and silencing them here would swap the process-global sys.stdout under
    the wave's worker threads, swallowing their result lines (#383)."""
    import tempfile
    fd, out = tempfile.mkstemp(suffix=".json", prefix="lineage_scope_")
    os.close(fd)
    try:
        import lineage_scope as _ls
        cmd = [sys.executable, "-X", "utf8", str(Path(_ls.__file__)), str(manifest),
               "--json", out]
        if board and os.path.isfile(str(board)):
            cmd += ["--board", str(board)]
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
        reps = json.loads(Path(out).read_text() or "[]")
        if not reps:
            return {"error": f"lineage_scope exited {p.returncode}: "
                             f"{(p.stdout + p.stderr).strip()[-300:]}"}
        return _ls.compact(reps[0])
    except Exception as e:  # noqa: BLE001 -- a report must never fail a board
        return {"error": f"{type(e).__name__}: {e}"}
    finally:
        try:
            os.remove(out)
        except OSError:
            pass


def lineage_scope_note(row):
    """One log line naming a row's unscoped nets, or ''."""
    try:
        import lineage_scope as _ls
        return _ls.describe(row or {})
    except Exception:
        return ""


def _kicad_grade(pcb, clearance, baseline=None):
    """KiCad's own DRC verdict on the final board (#316): copper-class
    violation count + the two-sided diff vs check_drc, graded with the
    netclass clearance equalized to the routed clearance. Returns Nones when
    kicad-cli is unavailable so replay grading still works everywhere.

    This is a THIN adapter over kicad_drc_compare.compare_board_data -- the
    SHARED per-board grading core the `kicad_drc_compare` CLI also uses, so the
    two tools produce identical numbers by construction (they no longer
    reimplement baseline subtraction or matching). The core does symmetric
    baseline subtraction (#405) on BOTH engines' items and the board-edge
    anchor reconciliation.

    `baseline` = the UNROUTED input board (#326/#338): its items are pre-existing
    design conditions (e.g. edge-connector pads inside the board's own
    copper_edge rule) that no routing can fix -- subtracted from both engines so
    kicad_drc/kicad_only reflect ROUTER-introduced items; the subtracted count
    is reported as kicad_preexisting."""
    _none = {"kicad_drc": None, "kicad_only": None, "checkdrc_only": None,
             "kicad_connection_width": None, "checkdrc_reconciled": None,
             "checkdrc_preexisting": None, "drc_keepout": None,
             "mask_openings": None, "left_out": None}
    try:
        sys.path.insert(0, str(REPO / "tests" / "stress"))
        from kicad_drc_compare import KICAD_CLI, compare_board_data
        if not os.path.exists(KICAD_CLI):
            return _none
        data = compare_board_data(pcb, clearance=float(clearance), baseline=baseline)
        if data is None or "skip" in data:
            return _none
        return {"kicad_drc": data["kicad"], "kicad_preexisting": data["kicad_preexisting"],
                # baseline-subtracted + accepted-removed check_drc count (== the
                # kicad_drc_compare CLI's `check_drc=N`): the ROUTER-ATTRIBUTABLE
                # real DRC, used for drc_real below so pre-existing input copper
                # doesn't inflate the summary.
                "checkdrc_reconciled": data["check_drc"],
                "checkdrc_preexisting": data["checkdrc_preexisting"],
                # The floor this row's kicad numbers were graded at (#439 takes
                # it from the BOARD, not the manifest). Two arms of one board
                # can differ here, and then their kicad counts are two different
                # rulers -- `clearance` alone says the manifest value for both
                # and hides it. See kicad_drc_compare.compare_board_data.
                "graded_clearance": data.get("graded_clearance"),
                "kicad_only": data["kicad_only"], "checkdrc_only": data["checkdrc_only"],
                "kicad_matched": data["matched"],
                "kicad_intentional_edge": data.get("kicad_intentional_edge", 0),
                "checkdrc_intentional_edge": data.get("checkdrc_intentional_edge", 0),
                # #406 min copper web (KiCad-only class; None = not graded).
                "kicad_connection_width": data.get("kicad_connection_width"),
                "connection_width_min": data.get("connection_width_min"),
                # The part of drc_real that is copper where the board allows
                # none, and what the board has beside the counted rows: a kind
                # the comparison sets aside is in the row, or an arm's 0 hides
                # it (one arm after another shipped a track through a part's
                # no-tracks area at drc_real 0).
                "drc_keepout": (data.get("keepout") or {}).get("check_drc"),
                # tracks and vias in the mask opening of another net's pad, on
                # both sides (KiCad: part of its solder_mask_bridge): in no
                # count above
                "mask_openings": data.get("mask_openings"),
                "left_out": {
                    "kicad": data.get("kicad_unclassified_new") or {},
                    "check_drc": data.get("checkdrc_left_out") or {},
                    "fingers": (data.get("keepout") or {}).get("fingers", 0),
                    "courtyards_overlap": data.get("courtyards_new", 0),
                    "starved_thermal": data.get("kicad_starved_thermal", 0),
                    "track_dangling": data.get("kicad_track_dangling", 0),
                    "kicad_capped": data.get("kicad_capped") or [],
                    "kicad_uncompared": data.get("kicad_uncompared") or {}}}
    except Exception:
        return _none


def grade(pcb, clearance, baseline=None):
    # Grade at the board's OWN recorded floors when the sibling .kicad_pro
    # exists (check_drc auto-grades from it -- the Stage-C clearance ledger
    # writes the true minimum every step used, including legitimate fine-tap
    # escalations BELOW the manifest --clearance). Grading such copper at the
    # manifest clearance manufactures phantom violations: nrfmicro's plane
    # repair fine-tapped R5.2 at a recorded 0.127 floor and the 0.2 manifest
    # grade counted +13 "regressions" on a board whose auto-grade is clean
    # (#347 A/B). The manifest clearance stays as the fallback for finals
    # shipped without a .kicad_pro (the daisho gap, #217).
    pro = Path(pcb).with_suffix(".kicad_pro")
    drc_args = [sys.executable, "-X", "utf8", str(REPO / 'py_router' / 'check_drc.py'), pcb, "--quiet"]
    # Auto-grade only when the .kicad_pro actually RECORDS a clearance: a
    # stock/minimal project copied through the chain has none, and check_drc
    # would silently fall back to 0.2 -- manufacturing phantom sub-clearance
    # violations on a 0.1-routed board (the tigard class, again).
    _recorded = None
    if pro.exists():
        try:
            import json as _json
            sys.path.insert(0, str(REPO))
            sys.path.insert(0, str(REPO / 'py_router'))  # #522
            sys.path.insert(0, str(REPO / 'py_placer'))  # #522/py_placer layout
            sys.path.insert(0, str(REPO / 'py_tools'))   # #522/py_placer layout
            from fix_kicad_drc_settings import project_copper_clearance
            with open(pro) as _f:
                _recorded = project_copper_clearance(_json.load(_f))
        except Exception:
            _recorded = None
    if _recorded is None:
        drc_args[-1:-1] = ["-c", clearance]
    # #962: the unrouted input is check_drc's --baseline too, so a via the input
    # already had in a paste opening is accepted `inherited-via-in-paste`
    # instead of counting against the router in `drc` (and in the `drc_real`
    # fallback below, when kicad-cli is unavailable).
    if baseline and os.path.exists(str(baseline)):
        drc_args += ["--baseline", str(baseline)]
    # ...and its JSON names what is left: via-in-paste is kept out of
    # `drc_real` on BOTH paths below (the kicad core splits it into its own
    # channel), so the grade does not depend on whether kicad-cli is present.
    import tempfile as _tf
    _fd, _drc_json = _tf.mkstemp(suffix='.json', prefix='abgrade_')
    os.close(_fd)
    drc_args += ["--json", _drc_json]
    drc = subprocess.run(drc_args, capture_output=True, text=True)
    _vip = _aside = 0
    try:
        with open(_drc_json, encoding='utf-8') as _fh:
            _by = json.load(_fh).get('by_type') or {}
        _vip = int(_by.get('via-in-paste', 0))
        # ...and the size and length rows, as the kicad core does
        sys.path.insert(0, str(REPO / "tests" / "stress"))
        from kicad_drc_compare import CD_LENGTH_TYPES, CD_SIZE_TYPES
        _aside = sum(int(_by.get(t, 0)) for t in CD_SIZE_TYPES | CD_LENGTH_TYPES)
    except Exception:
        _vip = _aside = 0
    finally:
        try:
            os.remove(_drc_json)
        except OSError:
            pass
    # NOT --quiet: the "Checking N routed nets" total (needed for completion %)
    # only prints in non-quiet mode; the unrouted/connectivity-issue counts print
    # either way.
    conn = subprocess.run([sys.executable, "-X", "utf8", str(REPO / 'py_router' / 'check_connected.py'), pcb],
                          capture_output=True, text=True)
    ctext = conn.stdout + conn.stderr
    total, incomplete, pct = _completion(ctext)
    out = {"drc": _drc_count(drc.stdout + drc.stderr), "conn": _conn_count(ctext),
           "nets_total": total, "nets_incomplete": incomplete, "completion_pct": pct,
           # Which BASIS nets_total is on, so a consumer never has to guess (or
           # sniff the commit) when a result set spans a grader change. It cost
           # two boards to learn: a sweep whose rows were graded partly before
           # and partly after the census fix had consumers reconstruct the
           # corrected total from rows that already carried it, double-counting
           # the unrouted nets and dropping those boards as "different chains".
           # "routed" (the pre-fix basis) never appears here -- only a legacy
           # row lacking the key is on it.
           "nets_total_basis": "gradeable",
           # #291: nets complete on the board whose only missing pads lie OFF
           # its outline -- named apart by check_connected, in no count above.
           "nets_offboard": _offboard_count(ctext),
           # An open only at pads the design shorts to another net (unroutable as
           # designed, outside nets_incomplete); and, counted IN nets_incomplete
           # (a route step targets the art, #659), the nets KiCad reports open
           # only where net-tagged art no route reached.
           "nets_art": _bucket_count(ctext, r"net\(s\) open in KiCad only where net-tagged copper art"),
           "nets_overlap": _bucket_count(ctext, r"net\(s\) open only at pads the design shorts")}
    out.update(_kicad_grade(pcb, clearance, baseline=baseline))
    # raw `drc` is the full check_drc count (NOT baseline-subtracted -- it counts
    # pre-existing input copper like edge-connector pads and chassis-ground pours).
    # `drc_real` is the ROUTER-ATTRIBUTABLE real DRC that compare()/the regression
    # gate grade on: prefer the shared grading core's reconciled check_drc count
    # (checkdrc_reconciled -- baseline-subtracted per #405 AND accepted-by-design
    # removed, identical to the kicad_drc_compare CLI's check_drc=N), so a track
    # routed into a pre-existing edge-exempt pad no longer looks like a regression
    # (orangecrab: raw drc 3 tracks-into-connector-pads -> reconciled 0). Falls back
    # to raw-minus-accepted-edge when kicad-cli (hence the core) is unavailable, and
    # to raw drc for pre-#408 summaries that lack the field.
    cie = out.get("checkdrc_intentional_edge") or 0
    out["drc_intentional_edge"] = cie
    out["drc_via_in_paste"] = _vip
    recon = out.get("checkdrc_reconciled")
    if recon is not None:
        out["drc_real"] = recon
    elif out["drc"] is not None:
        out["drc_real"] = max(0, out["drc"] - cie - _vip - _aside)
    else:
        out["drc_real"] = None
    return out


# Extra "OLD:NEW" prefix rewrites appended to every board's replay (--remap on
# redo_stress_test is append-able). Manifests bake the TOOL paths absolutely;
# redo_stress_test rewrites a recorded repo root onto the checkout it runs
# from (engine_remaps), so a wave launched from a git worktree replays that
# worktree's engine. Pass
#   --extra-remap /path/to/repo/:/path/to/repo/.claude/worktrees/<wt>/
# to replay ANOTHER checkout's engine from this one (an explicit remap of the
# recorded root wins over that default).
EXTRA_REMAPS = []


def do_board(set_dir, out_dir, label, board):
    manifest = set_dir / board / "redo_commands.sh"
    src = str(set_dir / board)
    dst = str(out_dir / board)
    Path(dst).mkdir(parents=True, exist_ok=True)
    txt = manifest.read_text()
    clr = route_clearance(txt)
    timings_path = f"{dst}/timings.json"
    with open(f"{dst}/_replay.log", "w") as log:
        # --workdir dst confines every command to the wave dir; combined with the
        # --remap it makes redo_stress_test's clobber guard authoritative (a manifest
        # whose baked paths don't match `src` aborts loudly instead of overwriting the
        # original run dir -- the copied-set footgun).
        _extra = []
        for _r in EXTRA_REMAPS:
            _extra += ["--remap", _r]
        rc = subprocess.run([sys.executable, str(REPO / "tests/stress/redo_stress_test.py"),
                             str(manifest), "--remap", f"{src}:{dst}"] + _extra
                            + ["--workdir", dst,
                               "--skip-checks", "--continue-on-error",
                               "--timings-out", timings_path],
                            stdout=log, stderr=subprocess.STDOUT).returncode
    # Per-step wall, CPU and peak RSS (for A/B cost comparison): the raw
    # per-command list and per-tool sums (route.py / route_planes.py / ... --
    # where a speedup lands), plus the board's totals and the host they ran on.
    timing = timing_fields(timings_path)
    # Coupled diff-pair completion is parsed from route_diff's JSON_SUMMARY in the
    # replay log (captured above), so it reflects what actually coupled-routed.
    log_path = f"{dst}/_replay.log"
    log_text = Path(log_path).read_text(errors="replace") if os.path.exists(log_path) else ""
    dp = _diff_pair_stats(log_text)
    # Deterministic search effort, summed over every JSON_SUMMARY in the
    # chain: wall/CPU comparisons across waves run at different times are
    # load-confounded (cloud hosts, local pools); iterations are byte-stable
    # per config and the only honest cross-run effort metric.
    total_iters = 0
    for m in re.finditer(r"JSON_SUMMARY:\s*(\{.*\})", log_text):
        try:
            total_iters += json.loads(m.group(1)).get("total_iterations", 0)
        except Exception:
            pass
    fname = final_output_name(txt)
    final = os.path.join(dst, fname) if fname else None
    done = bool(final) and os.path.exists(final)
    res = {"board": board, "clearance": clr, "replay_rc": rc,
           "final": fname if done else None, "chain_complete": done,
           "drc": None, "conn": None, "nets_total": None, "nets_incomplete": None,
           "completion_pct": None,
           **timing, "total_iterations": total_iters, "host": host_info(),
           # Chain shape, so a consumer can tell a routing result from a replay
           # artifact without re-reading the manifest (see rescue_steps).
           "rescue_steps": rescue_steps(txt),
           **dp}
    if done:
        # Unrouted-input baseline (#326/#338): the manifest's first command's
        # first .kicad_pcb argument is the pristine input board; its kicad
        # items are pre-existing design conditions subtracted from the
        # final's kicad grade (kicad_preexisting) so kicad_drc reflects
        # router-introduced items. Resolve a relative token against the board's
        # dest/src dirs (board0.kicad_pcb lives there after the remap).
        baseline = manifest_baseline(txt, dst, src)
        res.update(grade(final, clr, baseline=baseline))
    # Nets the chain never asks for: read off the manifest and its input board,
    # so it is reported for a broken chain too.
    res["lineage_scope"] = lineage_scope_row(manifest, manifest_baseline(txt, dst, src))
    dps = f"{res['diff_pairs_coupled']}/{res['diff_pairs_total']}" if res['diff_pairs_total'] else "-"
    fp_note = f" fp={res['peak_footprint_mb']}MB" if res.get("peak_footprint_mb") else ""
    # Say the floor the kicad numbers were graded at whenever it is NOT the one
    # the manifest asked for. #439 takes it from the board's own .kicad_pro, so
    # a writeback bug grades its own arm leniently and nothing on this line
    # would otherwise say so (a20_can: 0.0508 written by a 0.254 route step).
    gc = res.get("graded_clearance")
    gc_note = ""
    if gc is not None and clr is not None and abs(float(gc) - float(clr)) > 1e-9:
        gc_note = f" kdrc@{gc}(asked {clr})"
    print(f"[{label}] {board}: chain={'ok' if done else 'BROKEN'} "
          f"drc={res['drc']} kdrc={res.get('kicad_drc')}{gc_note} cw={res.get('kicad_connection_width')} "
          f"conn={res['conn']} compl={res['completion_pct']}% "
          f"dpair={dps} t={res['total_seconds']}s peak={res['peak_rss_mb']}MB{fp_note} final={res['final']}", flush=True)
    _ls = lineage_scope_note(res["lineage_scope"])
    if _ls:
        print(f"[{label}] {board}: LINEAGE SCOPE: {_ls}", flush=True)
    return res


def run_wave(set_dir, out_dir, label, jobs):
    # Skip dot-prefixed dirs: those are headless-worker artifacts (a paused /
    # NORESULT retry copy of a real board, e.g. `.framework_dock_noresult_...`),
    # not corpus boards -- the clean board dir is present separately (see memory
    # stress-headless-worker-noresult).
    boards = sorted(d.name for d in set_dir.iterdir()
                    if not d.name.startswith(".") and (d / "redo_commands.sh").exists())
    out_dir.mkdir(parents=True, exist_ok=True)
    ver = write_git_version(out_dir, REPO, label=label)  # provenance: which code produced this wave
    print(f"[{label}] code under test: {format_version(ver)}  (commit {ver.get('commit')})")
    print(f"[{label}] replaying {len(boards)} boards from {set_dir} -> {out_dir} ({jobs} parallel)")
    results = []
    summary = out_dir / "summary.json"

    def _flush():
        # #383: stream partial results to disk as boards finish, so a mid-run
        # death still leaves the completed boards' grades on disk (the wave
        # driver used to write summary.json only at the very end).
        summary.write_text(json.dumps(sorted(results, key=lambda r: r["board"]), indent=2))

    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
        fut_board = {ex.submit(do_board, set_dir, out_dir, label, b): b for b in boards}
        for f in concurrent.futures.as_completed(fut_board):  # report as boards finish
            b = fut_board[f]
            try:
                results.append(f.result())
            except BaseException as e:  # noqa: BLE001 -- one board must never kill the wave
                # #383: a worker raising SystemExit/KeyboardInterrupt (a bare
                # sys.exit() deep in a grading helper) used to propagate through
                # f.result() and out of main(), leaving NO summary and no error
                # line. Degrade that board to a NORESULT row and keep going.
                print(f"[{label}] {b}: NORESULT ({type(e).__name__}: {e})", flush=True)
                results.append({"board": b, "clearance": None, "replay_rc": None,
                                "final": None, "chain_complete": False,
                                "drc": None, "conn": None, "nets_total": None,
                                "nets_incomplete": None, "completion_pct": None,
                                "error": f"{type(e).__name__}: {e}"})
            _flush()
    results.sort(key=lambda r: r["board"])
    _flush()
    complete = sum(1 for r in results if r["chain_complete"])
    print(f"[{label}] wrote {summary}: {complete}/{len(results)} chains complete")
    return results


def regrade(out_dir, set_dir):
    """Re-grade an existing wave's final boards (no re-routing) and rewrite its
    summary.json -- e.g. after a grading fix like the route_clearance change, or
    to reuse a prior wave as a baseline."""
    out_dir = Path(out_dir); set_dir = Path(set_dir)
    # A regrade re-scores the final board and re-runs no command, so what the
    # RUN measured -- timing, steps, the arm, and the diff-pair outcome, which
    # only route_diff's own log carries -- is kept from the row being replaced.
    # A cloud harvest keeps boards but no _replay.log: re-deriving the pair
    # counts from an empty log zeroed every one of them.
    try:
        prev = {r.get("board"): r for r in
                json.loads((out_dir / "summary.json").read_text())}
    except (OSError, ValueError):
        prev = {}
    results = []
    for bdir in sorted(p for p in out_dir.iterdir() if p.is_dir()):
        b = bdir.name
        man = set_dir / b / "redo_commands.sh"
        if not man.exists():
            continue
        txt = man.read_text(); clr = route_clearance(txt)
        fname = final_output_name(txt)
        final = bdir / fname if fname else None
        done = bool(final) and final.exists()
        lp = bdir / "_replay.log"
        old = prev.get(b) or {}
        dp = _diff_pair_stats(lp.read_text(errors="replace") if lp.exists() else "")
        if not lp.exists() and all(k in old for k in dp):
            dp = {k: old[k] for k in dp}
        res = {"board": b, "clearance": clr, "replay_rc": 0,
               "final": fname if done else None, "chain_complete": done,
               "drc": None, "conn": None, "nets_total": None, "nets_incomplete": None,
               "completion_pct": None, **dp}
        res.update({k: old[k] for k in RUN_FIELDS if k in old})
        if done:
            # Resolve the unrouted-input baseline against the wave board dir and
            # the manifest's set dir (a relative board0.kicad_pcb token lives in
            # both) so #405 symmetric subtraction fires (see manifest_baseline).
            baseline = manifest_baseline(txt, bdir, set_dir / b)
            res.update(grade(str(final), clr, baseline=baseline))
        res["lineage_scope"] = lineage_scope_row(man, manifest_baseline(txt, bdir, set_dir / b))
        print(f"[regrade] {b}: chain={'ok' if done else 'BROKEN'} drc={res['drc']} "
              f"conn={res['conn']} compl={res['completion_pct']}%")
        _ls = lineage_scope_note(res["lineage_scope"])
        if _ls:
            print(f"[regrade] {b}: LINEAGE SCOPE: {_ls}")
        results.append(res)
    (out_dir / "summary.json").write_text(json.dumps(results, indent=2))
    print(f"[regrade] rewrote {out_dir/'summary.json'}")
    return results


def _fmt(v):
    return "-" if v is None else str(v)


#: More rows than this that KiCad alone has on a board are no rounding of a
#: grader's: the board is marked in a report.
KICAD_ONLY_HANDFUL = 4


def kicad_objections(pairs):
    """The lines of a report that name the boards KiCad faults where our own
    check does not: a row's `kicad_only`, copper violations in KiCad's DRC with
    no counterpart in check_drc's and not on the input board. `pairs` =
    [(name, base row, new row)], worst first in the new arm.

    `drc_real` counts what check_drc sees. A board of pads it read too short
    was 0 there, and 877 here, in every arm for months: the column was in the
    rows and no report printed it."""
    if not any(r.get('kicad_only') is not None for _name, b, n in pairs for r in (b, n)):
        return ["KiCad's own check ran in neither arm"]
    named = sorted(((n.get('kicad_only') or 0, b.get('kicad_only') or 0, name)
                    for name, b, n in pairs
                    if n.get('kicad_only') or b.get('kicad_only')),
                   key=lambda t: (-t[0], -t[1], t[2]))
    if not named:
        return ["KiCad faults no board where our check does not"]
    out = [f"KiCad has violations our check has not on {len(named)} board(s) (base -> new):"]
    for new, base, name in named:
        mark = '!!' if max(new, base) > KICAD_ONLY_HANDFUL else '  '
        out.append(f" {mark} {name:38s} {base:>4d} -> {new:<4d}"
                   + ("  LOOK AT THIS BOARD: its drc_real is not to be believed"
                      if new > KICAD_ONLY_HANDFUL else ''))
    return out


def web_delta(o, n):
    """(web delta, the two floors when they differ else None) for one board's
    pair of rows (#406, #2118). Each arm's kicad_connection_width is graded at
    that arm's OWN floor -- its .kicad_pro's min_track_width, which the
    post-route ledger lowers to the thinnest track that run laid -- so an arm
    that avoided one thin escalated track grades its copper on a stricter
    ruler. Two floors are two rulers (as graded_clearance): the delta is 0
    then, and the caller says why. A count or floor missing on either side
    contributes nothing / compares as before. ab_wave_report calls this too,
    so the two graders cannot diverge."""
    ocw, ncw = o.get("kicad_connection_width"), n.get("kicad_connection_width")
    ocwm, ncwm = o.get("connection_width_min"), n.get("connection_width_min")
    if (ocwm is not None and ncwm is not None
            and abs(float(ocwm) - float(ncwm)) > 1e-9):
        return 0, (ocwm, ncwm)
    return ((ncw - ocw) if (ocw is not None and ncw is not None) else 0), None


def compare(old_json, new_json):
    old = {r["board"]: r for r in json.loads(Path(old_json).read_text())}
    new = {r["board"]: r for r in json.loads(Path(new_json).read_text())}
    ov, nv = load_git_version(old_json), load_git_version(new_json)
    if ov or nv:
        print(f"code: old = {format_version(ov)}   new = {format_version(nv)}")
    boards = sorted(set(old) | set(new))
    # Connectivity is graded on TOTAL INCOMPLETE nets (unrouted + connectivity-issue
    # nets), NOT the "conn" (connectivity-issue) count alone: a net that loses its
    # copper entirely leaves the conn bucket for the unrouted bucket, so conn can
    # DROP while the board got worse. incomplete = nets_incomplete (falls back to
    # conn for pre-#-schema summaries that lack it).
    def _incompl(r):
        ni = r.get("nets_incomplete")
        return ni if ni is not None else r.get("conn")
    # #408: grade on drc_real (raw check_drc minus accepted-by-design edge items:
    # copper the router had to run into the edge band to reach an edge connector /
    # edge-mounted pad). Falls back to raw drc for pre-#408 summaries that lack it.
    def _drc(r):
        v = r.get("drc_real")
        return v if v is not None else r.get("drc")
    # #406 min copper web (kicad-cli class, graded when a floor is recorded).
    # None (not graded / pre-#406 summary / no kicad-cli) contributes no delta.
    def _cw(r):
        return r.get("kicad_connection_width")
    print(f"{'board':14} {'drc o->n':>11} {'connw o->n':>12} {'incompl o->n':>13} {'compl% o->n':>13} "
          f"{'dpair o->n':>13} {'time(s) o->n':>16} {'peakMB o->n':>15}  note")
    print("-" * 140)
    drc_delta = incompl_delta = dpair_delta = cw_delta = 0
    t_old = t_new = 0.0
    time_old, time_new = {}, {}   # per-tool wall-clock summed across boards (speedup view)
    pk_old, pk_new = {}, {}       # per-tool peak RSS = max across boards (memory view)
    for b in boards:
        o, n = old.get(b), new.get(b)
        oc = o and o["chain_complete"]
        nc = n and n["chain_complete"]
        if not (oc and nc):
            print(f"{b:14} {'-':>11} {'-':>12} {'-':>13} {'-':>13} {'-':>13} {'-':>16} {'-':>15}  chain incomplete "
                  f"(old={'ok' if oc else 'broken'}, new={'ok' if nc else 'broken'}) -- excluded")
            continue
        oi, ni = _incompl(o), _incompl(n)
        od, nd = _drc(o), _drc(n)
        dd = (nd - od) if (od is not None and nd is not None) else 0
        cd = (ni - oi) if (oi is not None and ni is not None) else 0  # incomplete-net delta
        ocw, ncw = _cw(o), _cw(n)
        cwd, web_floors = web_delta(o, n)   # (#406; 0 at two floors, #2118)
        drc_delta += dd; incompl_delta += cd; cw_delta += cwd
        # coupled diff-pair count (fewer coupled = quality regression)
        ocp, ncp = o.get("diff_pairs_coupled"), n.get("diff_pairs_coupled")
        odt, ndt = o.get("diff_pairs_total"), n.get("diff_pairs_total")
        dpd = (ncp - ocp) if (ocp is not None and ncp is not None) else 0
        dpair_delta += dpd
        dp_o = f"{ocp}/{odt}" if odt else "-"
        dp_n = f"{ncp}/{ndt}" if ndt else "-"
        to, tn = o.get("total_seconds"), n.get("total_seconds")
        if to is not None and tn is not None:
            t_old += to; t_new += tn
        for src, dst in ((o.get("time_by_tool", {}), time_old), (n.get("time_by_tool", {}), time_new)):
            for k, v in src.items():
                dst[k] = round(dst.get(k, 0.0) + v, 3)
        for src, dst in ((o.get("peak_by_tool", {}), pk_old), (n.get("peak_by_tool", {}), pk_new)):
            for k, v in src.items():
                dst[k] = round(max(dst.get(k, 0.0), v), 1)
        op, npc = o.get("completion_pct"), n.get("completion_pct")
        po, pn = o.get("peak_rss_mb"), n.get("peak_rss_mb")
        # Footprint (darwin) -- the memory number that actually catches #419-class
        # regressions RSS misses. Appended as an extra column only when present.
        pfo, pfn = o.get("peak_footprint_mb"), n.get("peak_footprint_mb")
        fp_col = f"  fp {_fmt(pfo):>6} -> {_fmt(pfn):<6}" if (pfo or pfn) else ""
        flag = ""
        if dd > 0 or cd > 0 or dpd < 0 or cwd > 0:    flag = "  <-- REGRESSION"
        elif dd < 0 or cd < 0 or dpd > 0 or cwd < 0:  flag = "  improved"
        # #408: annotate when accepted-by-design edge items were subtracted, so a
        # drop from raw drc to drc_real is visible rather than looking like noise.
        nie = n.get("drc_intentional_edge") or 0
        if nie:
            flag += f"  (#408 -{nie} edge accepted)"
        # The two arms' kicad-side numbers (connw here, kicad_drc in the rows)
        # are only comparable when both were graded at the SAME floor. #439
        # takes that floor from each board's OWN .kicad_pro, so an arm whose
        # writeback is wrong grades ITSELF leniently and the pair silently
        # compares two rulers. a20_can: v0.22.0 shipped a 0.0508 Default class
        # (#900) and reported 0 kicad items where the fixed arm, graded at the
        # 0.254 its route step asked for, reports 49. Name it rather than
        # quietly re-grading: which arm is right is a question about the
        # WRITEBACK, and the answer is not always the higher floor.
        if web_floors:
            flag += (f"  (web floors differ {web_floors[0]} vs {web_floors[1]}: "
                     f"connw {_fmt(ocw)} -> {_fmt(ncw)} not counted)")
        ogc, ngc = o.get("graded_clearance"), n.get("graded_clearance")
        if (ogc is not None and ngc is not None
                and abs(float(ogc) - float(ngc)) > 1e-9):
            flag += f"  <-- FLOORS DIFFER {ogc} vs {ngc}: kicad counts not comparable"
        speed = f"  ({to/tn:.2f}x)" if (to and tn) else ""
        print(f"{b:14} {_fmt(od):>4} -> {_fmt(nd):<4} {_fmt(ocw):>4} -> {_fmt(ncw):<4} "
              f"{_fmt(oi):>5} -> {_fmt(ni):<5} "
              f"{_fmt(op):>5} -> {_fmt(npc):<5} {dp_o:>5} -> {dp_n:<5} "
              f"{_fmt(to):>6} -> {_fmt(tn):<6}{speed:>9} {_fmt(po):>6} -> {_fmt(pn):<6}{fp_col}{flag}")
    print("-" * 140)
    verdict = ("REGRESSION" if (drc_delta > 0 or incompl_delta > 0
                                or dpair_delta < 0 or cw_delta > 0) else "no regression")
    print(f"net delta: drc {drc_delta:+d}, connection_width {cw_delta:+d} (#406), "
          f"incomplete nets {incompl_delta:+d} "
          f"(unrouted + connectivity-issue), coupled diff-pairs {dpair_delta:+d}"
          f"  ==>  {verdict}")
    # Boards whose final lineage never asks for some routable nets. A replay of
    # today's engine leaves those open whatever the change under test, so a
    # delta there can be the CHAIN's, not the engine's: one board's
    # recorded run got its 34 from a pre-#734 reconciliation that no longer
    # enrolls them.
    _unscoped = []
    for b in boards:
        _o = len(((old.get(b) or {}).get("lineage_scope") or {}).get("unscoped") or [])
        _n = len(((new.get(b) or {}).get("lineage_scope") or {}).get("unscoped") or [])
        if _o or _n:
            _unscoped.append(f"{b} {_o}->{_n}")
    if _unscoped:
        print(f"lineage scope: {len(_unscoped)} board(s) carry routable nets that "
              f"no step of the final lineage routes (unscoped, old->new): "
              f"{', '.join(_unscoped)}")
    if t_old and t_new:
        print(f"total replay wall-clock: {t_old:.1f}s -> {t_new:.1f}s  ({t_old/t_new:.2f}x)")
        print("\nper-tool: wall-clock (summed) and peak RSS (max) over boards complete in both:")
        print(f"  {'tool':28} {'t_old(s)':>9} {'t_new(s)':>9} {'speedup':>8}   "
              f"{'peak_old':>9} {'peak_new':>9}")
        for tool in sorted(set(time_old) | set(time_new), key=lambda k: -time_new.get(k, 0)):
            ot, nt = time_old.get(tool, 0.0), time_new.get(tool, 0.0)
            sp = f"{ot/nt:.2f}x" if nt else "-"
            print(f"  {tool:28} {ot:>9.1f} {nt:>9.1f} {sp:>8}   "
                  f"{pk_old.get(tool, 0):>8.0f}MB {pk_new.get(tool, 0):>8.0f}MB")
    else:
        print("(timing/peak not available in one/both summaries -- re-run waves with the "
              "current ab_replay_grade to capture per-step timing + peak memory)")
    return (drc_delta <= 0 and incompl_delta <= 0 and dpair_delta >= 0
            and cw_delta <= 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", help="Set runs dir, e.g. ~/Documents/kicad_stress_test/runs_set3")
    ap.add_argument("--out", help="Wave output dir (per code version)")
    ap.add_argument("--label", default="wave", help="Label for log lines (e.g. old / new)")
    ap.add_argument("--jobs", type=int, default=4, help="Boards in parallel (default 4)")
    ap.add_argument("--compare", nargs=2, metavar=("OLD.json", "NEW.json"),
                    help="Compare two wave summaries and print a regression table")
    ap.add_argument("--regrade", metavar="WAVE_DIR",
                    help="Re-grade an existing wave's finals (no re-routing) and rewrite its summary.json")
    ap.add_argument("--extra-remap", action="append", default=[], metavar="OLD:NEW",
                    help="Extra path-prefix rewrite for every replayed command. A replay "
                         "runs the tools of the checkout it is launched from; use this to "
                         "point a wave at another checkout's engine: "
                         "--extra-remap /repo/:/repo/.claude/worktrees/wt/")
    args = ap.parse_args()
    for _r in args.extra_remap:
        if ":" not in _r:
            ap.error(f"--extra-remap needs OLD:NEW, got {_r!r}")
    EXTRA_REMAPS[:] = args.extra_remap

    if args.compare:
        ok = compare(*args.compare)
        return 0 if ok else 1
    if args.regrade:
        if not args.set:
            ap.error("--regrade needs --set (for per-board manifests)")
        regrade(args.regrade, Path(args.set).expanduser())
        return 0
    if not args.set or not args.out:
        ap.error("--set and --out are required (or use --compare/--regrade)")
    run_wave(Path(args.set).expanduser(), Path(args.out).expanduser(), args.label, args.jobs)
    return 0


if __name__ == "__main__":
    sys.exit(main())
