#!/usr/bin/env python3
"""Replay a stress-test board run deterministically, with no LLM (issue #132).

The original board run is driven by an LLM agent following RUNBOOK.md, but every
routing/fanout/plane/check command goes through tests/stress/run_limited.sh,
which records each command (fully quoted argv + the cwd it ran in) to a manifest
(default <run-dir>/redo_commands.sh). This script replays that manifest to
reproduce the exact final board in seconds with no API calls -- which makes runs
reproducible and lets an engine change be A/B'd cleanly (replay the same manifest
with the change on vs off).

By default the replay is PRUNED to the file-dependency chain that produces the
final board (issue #231): the agent's superseded retries (a route command it ran
5x, only the last feeding downstream) and dead-end branches (an output nothing
consumes) are skipped. This is much faster and deterministic -- each kept command
re-reads its own input board, so dropping the overwritten writes can't change its
result. Pass --verbatim to replay every recorded command literally, and
--continue-on-error with it to get past a step that fails again. A command its
tool refuses before doing anything is never replayed (#1640): since then the
recorder does not keep one, and an older manifest's is skipped in either mode.

Usage:
  redo_stress_test.py <manifest> [--remap OLD:NEW ...] [--verbatim] [--skip-checks] [--dry-run]

--remap rewrites a path prefix in every argument, so a run whose intermediates
were written with absolute paths under one run dir can be replayed into a fresh
directory (the source board, referenced by its own absolute path, still resolves):
  redo_stress_test.py runs_set1/ottercast/redo_commands.sh \
      --remap /...kicad_stress_test/runs_set1/ottercast:/tmp/redo_A
"""

import argparse
import os
import json
import re
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

try:
    import resource as _resource   # POSIX only: per-command CPU via getrusage
except ImportError:                # Windows: no CPU figure is recorded
    _resource = None

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for _gitver when run as a script
# #522/py_placer layout. The engine dirs hang off the REPO ROOT, which is
# parent.parent.parent (tests/stress/ -> repo), not parent -- and the join
# must close before insert's second argument, or the module is a SyntaxError
# and every importer of it dies, gates included.
_ENGINE_ROOT = Path(__file__).resolve().parent.parent.parent
for _d in ('py_router', 'py_placer', 'py_tools'):
    sys.path.insert(0, os.path.join(str(_ENGINE_ROOT), _d))
from _gitver import write_git_version, format_version
from copy_board import SIBLING_EXTS  # one list, never a hand-written copy

REPO = Path(__file__).resolve().parent.parent.parent  # tests/stress/ -> repo root


def _tree_rss_kb(pid):
    """Resident set size (KB) of a process plus its direct children.

    Linux: read /proc directly -- no subprocess spawns (the ps path forks
    twice per 0.5s sample), and it works in slim containers that carry no
    procps at all (the Modal image's silent 0-MB rows). Elsewhere: ps, the
    same tree-RSS method run_limited.sh uses for its memory watchdog.

    Each PROCESS counts once, by its thread-group id. Under gVisor (Modal's
    sandbox) the children file lists a child's THREADS as well, and every
    thread's status reports the whole process's VmRSS: one 19-thread
    `kicad-cli pcb drc` under route.py was summed 19 times, so schoko's route
    step read 10.5 GB for ~1.3 GB of memory (761 MB route.py + 515 MB
    kicad-cli, measured in-process 2026-10-08)."""
    if os.path.isdir(f"/proc/{pid}"):
        total, seen = 0, set()
        pids = [str(pid)]
        try:
            with open(f"/proc/{pid}/task/{pid}/children") as f:
                pids += f.read().split()
        except Exception:
            pass
        for p_ in pids:
            try:
                tgid, rss = p_, 0
                with open(f"/proc/{p_}/status") as f:
                    for line in f:
                        if line.startswith("Tgid:"):
                            tgid = line.split()[1]
                        elif line.startswith("VmRSS:"):
                            rss = int(line.split()[1])
            except Exception:
                continue                   # exited between the two reads
            if tgid not in seen:
                seen.add(tgid)
                total += rss
        return total
    total = 0
    try:
        out = subprocess.run(["ps", "-o", "rss=", "-p", str(pid)],
                             capture_output=True, text=True).stdout
        total += sum(int(x) for x in out.split())
        kids = subprocess.run(["pgrep", "-P", str(pid)],
                              capture_output=True, text=True).stdout.split()
        for k in kids:
            o2 = subprocess.run(["ps", "-o", "rss=", "-p", k],
                                capture_output=True, text=True).stdout
            total += sum(int(x) for x in o2.split())
    except Exception:
        pass
    return total


def _footprint_mb(pid):
    """phys_footprint (MB) of one pid via /usr/bin/footprint (darwin only).

    macOS RSS (ps) under-reports the true memory a routing process holds:
    mimalloc-retained pages and GPU-driver / IOAccelerator-tagged regions
    (issue #419) are part of phys_footprint but not of the RSS ps reports.
    `footprint` is the authoritative number the OS uses for memory pressure.
    Returns 0.0 on any error or non-darwin."""
    if sys.platform != "darwin":
        return 0.0
    try:
        out = subprocess.run(["/usr/bin/footprint", str(pid)],
                             capture_output=True, text=True, timeout=15).stdout
        for line in out.splitlines():
            if "Footprint:" in line and "phys_footprint" not in line:
                parts = line.split("Footprint:")[1].strip().split()
                val = float(parts[0])
                unit = parts[1] if len(parts) > 1 else "MB"
                if unit == "GB":
                    val *= 1024
                elif unit == "KB":
                    val /= 1024
                return val
    except Exception:
        pass
    return 0.0


def _tree_footprint_mb(pid):
    """Sum phys_footprint (MB) of a process plus its direct children (darwin
    only). The footprint tool is ~10x costlier than `ps` (it forks and reads
    the VM map), so callers sample it coarsely (every few seconds), unlike the
    0.5s RSS cadence."""
    if sys.platform != "darwin":
        return 0.0
    total = _footprint_mb(pid)
    try:
        kids = subprocess.run(["pgrep", "-P", str(pid)],
                              capture_output=True, text=True).stdout.split()
        for k in kids:
            total += _footprint_mb(k)
    except Exception:
        pass
    return total


def _kill_tree(p):
    """Kill a replayed command and its children (the heavy router workers).

    POSIX kills the children `pgrep` names, then the wrapper. Windows has no
    pgrep (calling it raised FileNotFoundError out of the timeout path), and
    killing only the wrapper leaves its pool workers running, so `taskkill /T`
    takes the whole tree."""
    if sys.platform == "win32":
        subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)],
                       capture_output=True)
    else:
        for k in subprocess.run(["pgrep", "-P", str(p.pid)],
                                capture_output=True, text=True).stdout.split():
            try:
                os.kill(int(k), 9)
            except (ValueError, ProcessLookupError):
                pass
    try:
        p.kill()
    except ProcessLookupError:
        pass
    p.wait()


def run_with_peak_rss(argv, cwd, interval=0.5, timeout=None, footprint_interval=5.0,
                      env=None):
    """Run a command (inheriting stdout/stderr) while sampling its process-tree
    RSS; return (returncode, peak_rss_kb, timed_out, peak_footprint_mb). Lets the
    replay record per-step peak memory so an engine change's memory effect is
    comparable, not just its time.

    On darwin also samples /usr/bin/footprint (phys_footprint, MB) every
    ``footprint_interval`` seconds -- the authoritative memory number that
    captures mimalloc-retained + IOAccelerator-tagged memory RSS misses
    (issue #419). ``peak_footprint_mb`` is 0.0 on non-darwin.

    If timeout (seconds) is given and the command runs past it, kill the process
    tree and return timed_out=True. The original LLM run has a per-command cap
    (run_board.sh's 3-hour/command budget); the replay had none, so a board that
    wedges in rip-up (issue #211: ulx3s' 40-min+ non-terminating final route)
    could hang a whole sweep forever. A generous cap (default 3h) lets slow-but-
    finishing boards complete while still bailing a true non-termination.

    `env`: the child's whole environment (None inherits this process's)."""
    p = subprocess.Popen(argv, cwd=cwd, env=env)
    peak = 0
    peak_fp = 0.0
    start = time.time()
    # Sample footprint first at start+interval (not at t~0, which would catch
    # only the pre-allocation startup value); commands shorter than one interval
    # get no footprint sample and report 0 (honest -- they aren't the memory
    # concern #419 targets, which are the minutes-long heavy route.py steps).
    last_fp = start
    timed_out = False
    while p.poll() is None:
        peak = max(peak, _tree_rss_kb(p.pid))
        now = time.time()
        if sys.platform == "darwin" and now - last_fp >= footprint_interval:
            peak_fp = max(peak_fp, _tree_footprint_mb(p.pid))
            last_fp = now
        if timeout is not None and now - start > timeout:
            timed_out = True
            _kill_tree(p)
            break
        time.sleep(interval)
    return p.returncode, peak, timed_out, peak_fp


def parse_manifest(path):
    """Yield (cwd, argv) for each recorded command.

    A `# cwd=` line sets the working directory for every following command until
    the next `# cwd=` -- shell-faithful (a `cd` persists), NOT one-shot. run_limited.sh
    records a `# cwd=` before each command it wraps, so normally every command
    carries its own and the stickiness is a no-op. It matters for hand-spliced
    steps that share the preceding command's cwd: the de-hole `cp <step> <final>`
    + follow-up pair (#334/#345), where the `cp` consumes the `# cwd=` and the
    follow-up command has none of its own. Resetting to None there made the
    follow-up run in the launcher's cwd, breaking the relative-path chain
    (FileNotFoundError on the just-cp'd board) and falsely marking the board
    chain-broken under --remap.

    A command may span SEVERAL lines when one of its arguments contains
    newlines -- `--net-clearances '{ ...pretty-printed JSON... }'` is the real
    case (uncutgem_nv). Splitting per line raises "No closing quotation" and, in
    the shared parser, that killed the whole board: not just manifest_to_plan,
    but every replay path (redo_stress_test, ab_replay_grade, the Modal sweep).
    So lines are ACCUMULATED until shlex can split them, which is exactly the
    shell's own continuation rule. Newlines inside the quotes survive into the
    token, reproducing the recorded argument byte-for-byte.

    Two SHELL lines are directives here, not commands (#1337). A hand-written
    plan.sh starts with `cd <repo>` -- the routing skill requires it and
    route_plan_check enforces it -- and this read it as a command, so every
    command's cwd stayed None and its relative paths resolved against the
    manifest's folder: manifest_to_plan "rejected" a valid repo-relative
    `--intent`, and the pruner dropped every step upstream of it (gp14
    daplink: 4 plan steps where the chain has 7).
      * `cd DIR` sets the cwd exactly as `# cwd=` does, sticky. `~` expands;
        a relative DIR resolves against the cwd so far, else the manifest's
        folder. `cd` alone is $HOME. A `cd` sharing a line with more
        (`cd x && ...`) stays a command.
      * `export NAME=value ...` exports a knob to every LATER command, as
        the shell does: each export that `env_knobs.is_replay_knob` accepts
        joins the leading `NAME=value` prefix of every command after it
        (#1302; a command's own prefix still wins, as in the shell).
        Anything else exported -- REDO_MANIFEST, REDO_RUNDIR, PATH -- is the
        recording harness's, and is dropped: a replay that inherited
        REDO_MANIFEST would append to the ORIGINAL run's manifest.
    """
    cmds = []
    current_cwd = None
    exported = {}
    base = os.path.dirname(os.path.abspath(path))
    try:
        from env_knobs import is_replay_knob
    except Exception:                  # the engine dir missing: export none
        def is_replay_knob(_name):
            return False
    buf = ""
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.rstrip("\n")
            if not buf:
                # Directives/comments only apply BETWEEN commands -- mid-continuation
                # a '#' is data inside a quoted argument, not a comment.
                if line.startswith("# cwd="):
                    # The cwd was recorded with %q quoting on the value after 'cwd='.
                    current_cwd = " ".join(shlex.split(line[len("# cwd="):]))
                    continue
                if not line or line.startswith("#") or line in ("set -e",):
                    continue
                if line.startswith("#!"):
                    continue
                buf = line
            else:
                buf += "\n" + line
            try:
                argv = shlex.split(buf)
            except ValueError:
                continue  # unbalanced quote so far -> this command continues
            buf = ""
            if not argv:
                continue
            if argv[0] == "cd" and len(argv) <= 2:
                target = os.path.expanduser(argv[1] if len(argv) == 2 else "~")
                if not os.path.isabs(target):
                    target = os.path.join(current_cwd or base, target)
                current_cwd = os.path.normpath(target)
                continue
            if argv[0] == "export":
                for tok in argv[1:]:
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        if is_replay_knob(k):
                            exported[k] = v
                continue
            if exported:
                argv = [f"{k}={v}" for k, v in exported.items()] + argv
            cmds.append((current_cwd, argv))
    if buf.strip():
        # Genuinely unterminated at EOF: raise rather than silently drop the tail,
        # which would replay a TRUNCATED chain and look like a routing failure.
        raise ValueError(f"{path}: unterminated quote at end of manifest: {buf[:120]!r}")
    return cmds


# the parser lives beside the writer (`redo_record.env_prefix_tokens`), so
# every reader of a recorded line splits it the one way (#1302, #1497)
from redo_record import split_env_prefix  # noqa: E402


def relocate_moved_scripts(argv):
    """#522 default remap: recorded manifests bake repo-root script paths
    (…/KiCadRoutingTools/route.py), but the scripts live in py_router/,
    py_tools/ or py_placer/ (the placement split) now. For any argv token that is a repo .py path that no longer
    exists at root, rewrite it to its new home when exactly one exists. Runs
    AFTER user --remap rules so an explicit remap always wins. Old manifests
    replay transparently; new recordings carry the new paths and pass
    through untouched. RENAMES covers scripts whose basename changed too
    (route_disconnected_planes.py -> repair_planes.py, #562): applied only
    when the recorded path is dead, so an explicit --remap or a repo that
    still has the old name wins."""
    import os as _os
    RENAMES = {'route_disconnected_planes.py': 'repair_planes.py'}
    out = []
    for a in argv:
        if (a.endswith('.py') and not _os.path.exists(a)
                and _os.path.sep in a):
            d, b = _os.path.split(a)
            for name in (b, RENAMES.get(b)):
                if name is None:
                    continue
                for sub in ('', 'py_router', 'py_tools', 'py_placer'):
                    cand = _os.path.join(d, sub, name) if sub else _os.path.join(d, name)
                    if _os.path.exists(cand):
                        a = cand
                        break
                else:
                    continue
                break
        out.append(a)
    return out


_DRIVE = re.compile(r"[A-Za-z]:[\\/]")


def split_remap(rule):
    """`--remap OLD:NEW` -> (old, new), or None when it has no separating
    colon or an empty side. The split is at the first colon that is not a
    Windows drive letter's: `C:/a:C:/b` is ('C:/a', 'C:/b'), where a plain
    `split(":", 1)` read old = 'C' and rewrote every C in the manifest."""
    i = rule.find(":", 2 if _DRIVE.match(rule) else 0)
    if i <= 0 or i == len(rule) - 1:
        return None
    return rule[:i], rule[i + 1:]


def apply_remaps(argv, remaps):
    out = []
    for a in argv:
        for old, new in remaps:
            if old in a:
                a = a.replace(old, new)
        out.append(a)
    return out


def engine_remaps(manifest_text, remaps, recorded_engine=False):
    """The rewrite that makes a replay run THIS checkout's tools: [(recorded
    repo + '/', this repo + '/')], or [] when there is nothing to rewrite.

    A manifest names its tools by absolute path (<repo>/py_router/route.py),
    and a replay used to run whatever lived at that path. Recorded on this
    machine, that is the main checkout -- so a replay launched from a git
    worktree silently ran the main checkout's engine (relocate_moved_scripts
    rewrites only a DEAD path), while "Code under test" named the worktree's
    commit. The recorded root is read as the cloud replay reads it
    (sweep_lib.recorded_repo_prefix). Nothing is added when it IS this
    checkout, when a user --remap already rewrites it (an explicit
    `--remap <repo>/:<worktree>/` -- ab_replay_grade's --extra-remap -- still
    wins), or with --recorded-engine."""
    if recorded_engine:
        return []
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'modal_sweep'))
    from sweep_lib import recorded_repo_prefix
    rec = recorded_repo_prefix(manifest_text)
    if not rec:
        return []
    rec = rec.rstrip('/\\')
    own = str(REPO)
    if os.path.normcase(os.path.realpath(rec)) == os.path.normcase(os.path.realpath(own)):
        return []
    for old, _new in remaps:
        old = old.rstrip('/\\')
        if old and (rec + '/').startswith(old + '/'):
            return []
    # Only a CHECKOUT of this repo is rewritten: every tool the manifest runs
    # from under the recorded root must be here too (a moved script found
    # where relocate_moved_scripts finds it). A hand-made manifest running a
    # helper from a scratch folder names no such root.
    tools = sorted(set(re.findall(re.escape(rec) + r"/(\S+?\.py)(?=\s|$|['\"])", manifest_text)))
    missing = [t for t in tools
               if not os.path.exists(relocate_moved_scripts([os.path.join(own, t)])[0])]
    if not tools or missing:
        if tools:
            print(f"Engine: the recorded {rec}/ is kept -- this checkout has no "
                  f"{', '.join(missing[:3])}" + (" ..." if len(missing) > 3 else ""))
        return []
    return [(rec + '/', own + '/')]


#: The write flag that makes a check_* tool's command a COPPER step: it writes
#: a board a chain continues from, and records itself (#1397). Matched with
#: argparse's own rule that an unambiguous prefix of a long option is it.
CHECK_WRITE_FLAGS = ("--keep-staged",)


def _writes_board(argv):
    for a in argv:
        name = a.split("=", 1)[0]
        if len(name) > 2 and name.startswith("--") and any(
                f.startswith(name) for f in CHECK_WRITE_FLAGS):
            return True
    return False


def _is_check_tool(argv):
    return any(os.path.basename(a).startswith("check_") for a in argv)


def is_check_cmd(argv):
    """A check: a check_* tool that reads boards and writes none. A check_*
    command with a write flag (`check_join --keep-staged OUT`, #1637) is a
    copper step to every reader of a manifest -- the pruner, contamination,
    seeding, the clobber guard, --skip-checks, the plan converters --
    because a chain continues from the board it writes."""
    return _is_check_tool(argv) and not _writes_board(argv)


def mirror_project_sibling(argv, cwd):
    """After a `cp`/`mv` of a .kicad_pcb, carry its siblings too.

    Routing steps record the run's true DRC floor (the smallest clearance / via /
    hole-to-hole actually used, incl. fine-tap escalations below nominal) in the
    output board's sibling `.kicad_pro`; `check_drc` and the KiCad grader read it
    back so legitimately-tight copper is graded at the floor it was routed to, not
    the board's looser design netclass. A bare `cp step.kicad_pcb final.kicad_pcb`
    (the de-hole rename, #334/#345) copies only the .kicad_pcb, stranding
    `final.kicad_pcb` with NO .kicad_pro -- so grading silently falls back to the
    board's default netclass and manufactures phantom clearance/hole violations on
    fine-tapped copper (#403/#326). The same holds for the board's `.kicad_dru`
    custom rules (#498) and its design brief (#711, #1253), which every later
    step reads from its input's sibling: every `copy_board.SIBLING_EXTS` sibling
    travels with the board it describes (#1721)."""
    if not argv or argv[0] not in ("cp", "mv"):
        return
    pcbs = [a for a in argv[1:] if a.endswith(".kicad_pcb")]
    if len(pcbs) != 2:  # only a plain <src> <dst> rename/copy
        return
    def _resolve(p):
        return p if os.path.isabs(p) else os.path.join(cwd or ".", p)
    src_stem = _resolve(pcbs[0])[:-len(".kicad_pcb")]
    dst_stem = _resolve(pcbs[1])[:-len(".kicad_pcb")]
    if os.path.abspath(src_stem) == os.path.abspath(dst_stem):
        return
    for ext in SIBLING_EXTS:
        src_sib, dst_sib = src_stem + ext, dst_stem + ext
        if not os.path.isfile(src_sib):
            continue
        try:
            if argv[0] == "mv":
                shutil.move(src_sib, dst_sib)
            else:
                shutil.copy2(src_sib, dst_sib)
            print(f"    mirrored sibling -> {os.path.basename(dst_sib)}")
        except OSError as e:
            print(f"    (could not mirror {ext}: {e})")


def board_io(argv):
    """Return (input_basenames, output_basename) for a command's .kicad_pcb args.

    Convention for every tool here: the LAST .kicad_pcb token is the output and
    the earlier ones are inputs -- this covers both positional `<in> <out>`
    (route*.py, place_fanout_clearance.py) and `<in> --output <out>`
    (bga_fanout.py, qfn_fanout.py), because the --output value still appears after
    the input in argv. Boards are keyed by BASENAME so the dependency analysis is
    invariant under --remap / --workdir path rewriting (issue #231). Returns
    ([], None) when the command names no board (e.g. `--help`).

    ONE board token is the exception, and it is not the output unless a write
    flag introduces it. A READ-ONLY step names its board once and writes
    nothing -- hexberry_fpga records
    `qfn_fanout.py step1_planes.kicad_pcb --component U7 ... --dry-run`.
    Under the bare last-token rule `toks[:-1]` is empty, so that command was
    read as a PRODUCER of the board it only reads. It then took over
    `producer['step1_planes.kicad_pcb']` from the real route_planes step, the
    backward walk kept it instead, and the plane step was pruned out -- every
    later step died on `FileNotFoundError: step1_planes.kicad_pcb`, in 2.6s,
    identically in both A/B arms, so the board was excluded from every corpus
    A/B. The chain-HOLE warning could not fire either: from the pruner's own
    view that board was produced. Measured over all 402 recorded manifests,
    2665 of 2666 board-bearing non-check commands carry >= 2 board tokens and
    are untouched by this branch; hexberry's is the only single-token one.

    `--output=<board>` is read as the board too. A joined token ENDS with
    .kicad_pcb, so the bare scan took the whole `--output=b.kicad_pcb` string
    as the board's name -- latent (no recorded manifest spells it that way)
    but wrong for both the output and this branch's write-flag test."""
    ins, out = board_tokens(argv)
    return ([os.path.basename(b) for b in ins],
            os.path.basename(out) if out is not None else None)


def boards_read(ins, out):
    """Which of a command's `board_io` inputs it READS. An input equal to its
    output is the output named twice (`route_diff.py a b --output b`, which
    the recorded manifests carry) unless it is the only input: `route.py s1b
    s1b` reads s1b (#1708). Keys are whatever the caller compares (basenames
    or resolved paths)."""
    others = [b for b in ins if b != out]
    return others if others else list(ins)


#: Options that name a board the step READS beside its input. Such a board is
#: never the output, wherever it stands: `autoroute.py in out --finish --given b`.
READ_BOARD_FLAGS = ("--given", "--baseline")


def board_tokens(argv):
    """`board_io`'s reading with each board AS WRITTEN rather than by
    basename: (input tokens, output token or None). For a reader that keys
    boards by their resolved path -- route_plan_check's provenance rule
    (#1708) -- where two folders' `s1.kicad_pcb` are different boards."""
    def _named_board(a):
        return a.split("=", 1)[1] if a.startswith("-") and "=" in a else a

    vals = [_named_board(a) for a in argv]
    idx = [i for i, v in enumerate(vals) if v.endswith(".kicad_pcb")]
    read = [i for i in idx if i and argv[i - 1] in READ_BOARD_FLAGS
            or argv[i] != vals[i] and argv[i].split("=", 1)[0] in READ_BOARD_FLAGS]
    if read:
        ins, out = board_tokens([a for i, a in enumerate(argv) if i not in read])
        return ins + [vals[i] for i in read], out
    if not idx:
        return [], None
    if len(idx) == 1:
        i = idx[0]
        prev = argv[i - 1] if i > 0 else ""
        written = prev in ("--output", "-o") or argv[i].startswith("--output=")
        if not written:
            return [vals[i]], None
    return [vals[i] for i in idx[:-1]], vals[idx[-1]]


def run_site(cwd, argv, remaps=(), workdir=None, engine=()):
    """(cwd, argv) as the replay RUNS a recorded command: `--remap` applied to
    its argv and its cwd, then `engine` (engine_remaps) to its argv, and every
    command in `--workdir` when one is given (the run loop's own reading, #1776)."""
    argv = apply_remaps(argv, remaps) if remaps else list(argv)
    if engine:
        argv = apply_remaps(argv, engine)
    if workdir:
        return workdir, argv
    return (apply_remaps([cwd], remaps)[0] if cwd and remaps else cwd), argv


def refused_commands(cmds, manifest=None, remaps=(), workdir=None, engine=()):
    """{index: why} for every command its tool would refuse before doing
    anything (cli_argv_check): at argparse, or in a post-parse check its main
    makes on the arguments or on a file they name, resolved against the
    command's cwd (else the manifest's folder).

    That cwd is where the replay will RUN the command (#1776): with `remaps`
    applied to its argv and cwd, in `workdir` when given -- so a replay judges
    a named file (an `--intent`, a `--fab-overrides`) after seeding it there,
    not in the recorded folder, which may be gone, or back and empty after an
    in-place replay re-created it. Without either (a converter reading the
    manifest, an in-place replay) that is the recorded cwd.

    A refused command ran nothing and wrote no board. Since #1640 the
    recorder takes such a command back out of the manifest; this reads the
    ones an older manifest still carries. Checks and `--help` are not asked.
    The parser is TODAY'S (see cli_argv_check), and only the tools it knows
    are judged."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from cli_argv_check import rejection
    here = os.path.dirname(os.path.abspath(manifest)) if manifest else None
    out = {}
    for i, (_cwd, argv) in enumerate(cmds):
        if is_check_cmd(argv) or '--help' in argv or '-h' in argv:
            continue
        cwd, argv = run_site(_cwd, argv, remaps, workdir, engine)
        why = rejection(argv, cwd=cwd or here)
        if why:
            out[i] = why
    return out


def compute_prune_keep(cmds, refused=None, final_board=None):
    """Indices (0-based) of the commands needed to reproduce the final board.

    Builds the file-dependency DAG (issue #231) and keeps only the transitive
    chain feeding the final board, dropping the agent's superseded retries and
    dead-end branches:

    - Forward pass tracks `producer[board] = last command index that wrote it`, so
      a command's inputs bind to the THEN-CURRENT producer -- i.e. the last write
      before that read. A board rewritten N times therefore links only its last
      writer to whoever consumes it; the earlier writes gain no dependents.
    - The final target is the last non-check command that writes a board.
    - keep = the final command + everything transitively reachable through those
      input->producer edges. Non-chain non-check commands (superseded writes,
      never-consumed dead ends like `*_retry`) fall out.
    - A check command is kept only if every board it reads is still produced by
      the kept chain or is an external/seeded input (never produced by any
      command) -- so we never check a board no kept command makes.

    Returns (keep:set[int], info:dict) where info has final_index, final_board,
    and the dropped non-check indices (for a transparent report).

    Caveat (issue #231): keeping the last writer of each consumed board assumes
    that writer SUCCEEDED in the original run -- true when the agent only advanced
    after a success, the normal case. The manifest records no exit status, so a
    rare "earlier attempt succeeded, later attempt failed" ordering would keep a
    failing command; rerun with --verbatim --continue-on-error if a pruned
    replay fails. A command its tool REFUSES is never recorded since #1640
    (redo_record takes the record back); for an older manifest, `refused`
    ({index: why}, `refused_commands`) names the ones the tool's own parser
    refuses, and they are pruned as if they were not in the manifest.

    `final_board` (a basename) is the board to reproduce, when the run kept
    one that is not the last board written (#1638: a rejected last try); its
    LAST writer is the final command. Default: the last board written."""
    n = len(cmds)
    refused = refused or {}
    producer = {}
    deps = [set() for _ in range(n)]
    out_of = [None] * n
    in_of = [[] for _ in range(n)]
    # inputs no EARLIER command wrote -- the step's own output does not count,
    # nor does a later step's (#1708: `route.py s1b s1b` with nothing writing
    # s1b first is a hole, and its tool refuses it)
    unwritten_in = [[] for _ in range(n)]
    seed_ok = set()
    final = None
    for i, (_cwd, argv) in enumerate(cmds):
        if i in refused:
            continue  # ran nothing and wrote no board
        ins, out = board_io(argv)
        in_of[i] = ins
        if is_check_cmd(argv):
            continue  # reads boards but produces none; not part of the producer chain
        out_of[i] = out
        unwritten_in[i] = [b for b in boards_read(ins, out)
                           if b not in producer]
        if not producer:        # read before any command wrote a board: a seed
            seed_ok.update(unwritten_in[i])
        deps[i] = {producer[b] for b in ins if b in producer}
        if out is not None:
            producer[out] = i
            if final_board is None or out == os.path.basename(final_board):
                final = i

    if final is None:
        return (set(range(n)) - set(refused),
                {"final_index": None, "final_board": None, "dropped": []})

    keep = set()
    stack = [final]
    while stack:
        j = stack.pop()
        if j in keep:
            continue
        keep.add(j)
        stack.extend(deps[j])

    produced_any = {o for o in out_of if o}
    produced_kept = {out_of[i] for i in keep if out_of[i]}
    for i, (_cwd, argv) in enumerate(cmds):
        if not is_check_cmd(argv) or i in refused:
            continue
        # keep a check iff every board it reads exists after pruning
        if all(b in produced_kept or b not in produced_any for b in in_of[i]):
            keep.add(i)

    dropped = [i for i in range(n) if i not in keep and not is_check_cmd(cmds[i][1])
               and i not in refused]

    # CHAIN-HOLE detection (zynq final_board lesson): a kept command reading a
    # board that no EARLIER recorded command produces is normally just the seed input
    # (read before any command wrote a board, #1735 -- not the first command's
    # inputs, which a leading `--help` leaves empty). Any OTHER unproduced input means the agent hand-created
    # a board mid-run (cp/mv is not recorded), so the pruner cannot see past
    # it -- the replay would silently run current code on STALE original-run
    # copper and the A/B verdict is contaminated. Callers must warn loudly.
    holes = sorted({b for i in keep if not is_check_cmd(cmds[i][1])
                    for b in unwritten_in[i]
                    if b not in seed_ok and str(b).endswith('.kicad_pcb')})
    return keep, {"final_index": final, "final_board": out_of[final],
                  "dropped": dropped, "chain_holes": holes}


def compute_contamination(cmds, written=None):
    """Which outputs of a replay carry STALE original-run copper (issue #315
    post-mortem: zynq's step5d read `final_board.kicad_pcb`, a file the worker
    cp'd mid-run that no manifest command regenerates, so a --verbatim replay
    silently grafted the ORIGINAL run's copper into every later step and the
    'fix still broken at step5e' verdict was contamination, not code).

    A command is TAINTED if it reads a chain-hole file (a .kicad_pcb no command
    produces, other than the seeds read before any output) or reads a board whose
    latest producer is tainted. Returns (holes, tainted_outputs, last_clean_out):
    the hole files, every tainted output board, and the last board written by a
    clean command -- the artifact a grader should use.

    "Produces" means an EARLIER command wrote it: a command reading its own
    output path, or a board only a later command writes, reads a hole
    (#1708) -- its tool refuses a missing input, or reads a stale file.

    `written` (indices into `cmds`) names the commands whose boards the replay
    WRITES, when that is fewer than `cmds` (a pruned replay, #1776): the holes
    and the taint are still read off the whole chain, since a pruned step
    still decides which board is a hole, but only a written board is named as
    tainted or as the one to grade."""
    produced_before = set()

    holes = set()
    tainted_boards = set()
    tainted_outputs = []
    last_clean_out = None
    seen_output = False
    seed_ok = set()
    for k, (_cwd, argv) in enumerate(cmds):
        if is_check_cmd(argv):
            continue
        ins, out = board_io(argv)
        named = written is None or k in written
        # An unproduced input is a legit external seed when it is first read
        # before ANY output exists (the source board, a hand-copied `*_input`
        # seed). An unproduced input first read mid-chain is original-run
        # copper the replay can't regenerate, whether the manifest spelled its
        # path absolute or relative (board_io keys boards by basename, #1735).
        cmd_holes = set()
        for b in boards_read(ins, out):
            if not str(b).endswith('.kicad_pcb') or b in produced_before or b in seed_ok:
                continue
            if not seen_output:
                seed_ok.add(b)
            else:
                cmd_holes.add(b)
        holes |= cmd_holes
        tainted = bool(cmd_holes) or any(b in tainted_boards for b in ins)
        if out:
            seen_output = True
            produced_before.add(out)
            if tainted:
                tainted_boards.add(out)
                if named:
                    tainted_outputs.append(out)
            else:
                tainted_boards.discard(out)  # a clean rewrite launders the name
                if named:
                    last_clean_out = out
    return sorted(holes), tainted_outputs, last_clean_out


def warn_contamination(cmds, refused_writers=None, written=None):
    """Print the replay-contamination warning (both pruned and verbatim modes)
    over `cmds`, the recorded chain less its refused commands. `written`
    (indices into `cmds`) are the commands this replay RUNS, so the board it
    says to grade is one the replay writes (#1776). `refused_writers` ({board
    basename: (1-based index, why)}) names the holes a refused command would
    have filled: the replay made those, not the agent.
    Returns True if any contamination was found."""
    holes, tainted, last_clean = compute_contamination(cmds, written)
    if not holes:
        return False
    refused_writers = refused_writers or {}
    copied = [h for h in holes if h not in refused_writers]
    print("\n" + "!" * 70)
    print("WARNING: REPLAY CONTAMINATION -- these input board(s) are produced by")
    print("no command this replay runs, so the replay seeds them from the")
    print("ORIGINAL run dir with the ORIGINAL code's copper:")
    for h in holes:
        if h in refused_writers:
            i, why = refused_writers[h]
            print(f"    {h}  (its writer [{i}] is refused here: {why})")
        else:
            print(f"    {h}")
    if copied:
        which = "them" if len(copied) == len(holes) else ", ".join(copied)
        print(f"No recorded command writes {which}: the agent cp/mv'd them mid-run.")
    if tainted:
        print("Every output downstream of them is part original-run copper -- do NOT")
        print("grade these to judge current code:")
        for t in tainted:
            print(f"    {t}")
    if last_clean:
        print(f"Last output with fully current-code ancestry (grade THIS): {last_clean}")
    else:
        print("No board this replay writes has fully current-code ancestry.")
    print("!" * 70 + "\n")
    return True


def seed_input_boards(manifest, cmds, dest_dir):
    """Copy 'input-only' relative .kicad_pcb files into the replay dest dir.

    Some runs start from a board the agent renamed/copied into the run dir (e.g.
    `<board>_input.kicad_pcb`) WITHOUT that copy being a recorded command, then
    reference it by a RELATIVE path. On replay into a fresh dir those files don't
    exist, so the very first command fails and the whole chain breaks (e.g.
    usb_sniffer). Such files are 'input-only': referenced as an argument but never
    produced as any command's output. Copy them from the manifest's own dir (the
    original run dir) into dest so relative-path inputs resolve.

    Absolute-path inputs (the source board under boards_unrouted*/) already resolve
    and are skipped. Returns the list of basenames seeded."""
    def kpcb(argv):
        return [t for t in argv if t.endswith(".kicad_pcb")]
    produced, referenced = set(), set()
    for _cwd, argv in cmds:
        if is_check_cmd(argv):
            continue
        toks = kpcb(argv)
        if toks:
            produced.add(os.path.basename(toks[-1]))  # last .kicad_pcb = output
        for t in toks:
            referenced.add(t)
    src_dir = os.path.dirname(os.path.abspath(manifest))
    seeded = []
    for t in sorted(referenced):
        base = os.path.basename(t)
        if os.path.isabs(t) or base in produced:
            continue  # absolute inputs resolve already; produced files get written
        src = os.path.join(src_dir, base)
        dst = os.path.join(dest_dir, base)
        if os.path.exists(src) and not os.path.exists(dst):
            shutil.copy2(src, dst)
            seeded.append(base)
            # Carry every sibling too (same custody rule as
            # mirror_project_sibling, the one list copy_board.SIBLING_EXTS):
            # the seed board's project holds the design's real DRC rules --
            # min_copper_edge_clearance above all (#338: an 0.01 edge rule
            # lost at seed -> the planes step wrote its 0.5 zone-pullback
            # default as the constraint -> 82 phantom kicad edge items; an
            # 0.5 rule lost -> route steps never honored the band). Floors
            # applied downstream are lower-only, so carrying the project is
            # always safe. Its `.kicad_dru` (#498) and design brief (#1253)
            # are read by every routing step from its input's sibling and by
            # nothing else, so a seed without them replays the whole chain
            # without the project's custom rules and reports success (#1721).
            src_stem = src[:-len(".kicad_pcb")]
            dst_stem = dst[:-len(".kicad_pcb")]
            # Stem-mismatch fallback (the openstint gap): stress workers
            # RENAMED the pristine board into the run dir (board0.kicad_pcb)
            # but left the project under the ORIGINAL board name
            # (<run_dir_name>.kicad_pro), so no same-stem sibling exists and
            # the design's DRC rules (0.3 edge on openstint) silently vanish
            # for the whole chain. The run dir is named after the board, so
            # those siblings are the pristine project's -- carry them under
            # the seeded stem.
            board_stem = os.path.join(
                src_dir, os.path.basename(os.path.normpath(src_dir)))
            for ext in SIBLING_EXTS:
                src_sib, dst_sib = src_stem + ext, dst_stem + ext
                if not os.path.exists(src_sib) and os.path.exists(board_stem + ext):
                    print(f"    (seed {base}: no same-stem {ext}; carrying "
                          f"{os.path.basename(board_stem + ext)} as "
                          f"{os.path.basename(dst_sib)})")
                    src_sib = board_stem + ext
                if os.path.exists(src_sib) and not os.path.exists(dst_sib):
                    shutil.copy2(src_sib, dst_sib)
                    seeded.append(os.path.basename(dst_sib))
    return seeded


# Flags whose VALUE is a file the command WRITES. A produced file may already
# exist in the original run dir, so copying it would pre-seed a stale output.
_OUTPUT_FLAGS = frozenset({
    "-o", "--out", "--output", "--json-out", "--timings-out",
    "--report", "--log", "--save", "--dump",
})


def seed_side_files(manifest, cmds, dest_dir):
    """Copy relative NON-BOARD side-files (e.g. `--net-clearances foo.json`)
    into the replay dest dir.

    seed_input_boards only carries .kicad_pcb. A manifest step may also take a
    file argument that lives in the original run dir and is produced by no
    recorded command -- artix_devboard's
    `--net-clearances net_clearances_1v8.json`. Under --remap/--workdir that
    file does not exist in the fresh dir, so the step dies with
    FileNotFoundError while the replay still exits rc=0: the chain is silently
    TRUNCATED and the missing final board looks like a routing failure.

    A token is seeded only when it EXISTS as a file next to the manifest AND
    carries an alphabetic extension. Existence alone is not enough and an
    extension test alone is not enough: manifests are full of numeric values
    (`--clearance 0.25` parses as extension `.25`) and net names (`+3.3V` ->
    `.3V`), so a run dir happening to contain a file named `0.25` must not make
    a flag VALUE look seedable. Requiring `.json`/`.txt`-style alphabetic
    extensions rejects both. Values of known output flags are skipped so a
    produced file is never pre-seeded. Returns the seeded relative paths."""
    src_dir = os.path.dirname(os.path.abspath(manifest))
    seeded = []
    for _cwd, argv in cmds:
        for i, tok in enumerate(argv):
            if not tok or tok.startswith("-") or os.path.isabs(tok):
                continue
            if tok.endswith((".kicad_pcb", ".kicad_pro", ".py")):
                continue  # boards/projects: seed_input_boards + mirror_project_sibling
            if i and argv[i - 1] in _OUTPUT_FLAGS:
                continue
            ext = os.path.splitext(tok)[1]
            if len(ext) < 2 or not ext[1:].isalpha():
                continue  # 0.25 -> '.25', +3.3V -> '.3V': flag values, not files
            src = os.path.join(src_dir, tok)
            dst = os.path.join(dest_dir, tok)
            if not os.path.isfile(src) or os.path.exists(dst):
                continue
            os.makedirs(os.path.dirname(dst) or ".", exist_ok=True)
            shutil.copy2(src, dst)
            seeded.append(tok)
    return seeded


def main():
    ap = argparse.ArgumentParser(description="Replay a recorded stress-test manifest (no LLM).")
    ap.add_argument("manifest", help="Path to redo_commands.sh manifest")
    ap.add_argument("--remap", action="append", default=[],
                    help="OLD:NEW path-prefix rewrite applied to every argument (repeatable)")
    ap.add_argument("--workdir", metavar="DIR",
                    help="Run EVERY command in DIR (created if needed), ignoring each "
                         "command's recorded `# cwd=`. Use this to replay into a fresh "
                         "directory: the manifest's relative output paths then chain "
                         "correctly inside DIR. Without it, a command runs in its recorded "
                         "cwd -- which silently OVERWRITES the original run's boards if "
                         "that cwd isn't covered by --remap. The source board (absolute "
                         "path) still resolves either way.")
    ap.add_argument("--skip-checks", action="store_true",
                    help="Skip check_*.py commands (they do not mutate the board; a "
                         "check_join --keep-staged writes one, and is replayed)")
    ap.add_argument("--verbatim", action="store_true",
                    help="Replay EVERY recorded command in order, including the agent's "
                         "superseded retries and dead-end branches. By default the replay "
                         "PRUNES to the file-dependency chain that produces the final "
                         "board (issue #231) -- much faster on dense boards (e.g. a "
                         "signal-route command recorded 5x runs once) and deterministic "
                         "(each kept command re-reads its own input, independent of the "
                         "dropped writes). Use --verbatim to reproduce the literal "
                         "sequence, or -- with --continue-on-error, which gets past "
                         "a step that fails again -- if a pruned replay fails on a "
                         "failed-retry ordering (see compute_prune_keep()). A command "
                         "its tool refuses at parsing is skipped in either mode.")
    ap.add_argument("--dry-run", action="store_true", help="Print the plan, run nothing")
    ap.add_argument("--skip-validate", action="store_true",
                    help="Skip the parser-parity validation (validate_pcb_data.py: "
                         "pcbnew-built PCBData vs text parse) of the final board. "
                         "The validation needs KiCad's bundled python and adds one "
                         "board load; it is non-fatal either way.")
    ap.add_argument("--continue-on-error", action="store_true",
                    help="Keep going if a command fails (default: replicate the agent's "
                         "sequence, where a failed step is followed by its retry)")
    ap.add_argument("--timings-out", metavar="PATH",
                    help="Write per-command wall-clock timings to PATH (JSON) for "
                         "comparison across code versions")
    ap.add_argument("--timeout", type=float, default=10800, metavar="SECONDS",
                    help="Per-command wall-clock cap (default 10800 = 3h). A command "
                         "that runs past it is killed (process tree) and counted as a "
                         "failure, so a non-terminating board (issue #211) can't wedge "
                         "the whole replay forever. Pass 0 to disable the cap.")
    ap.add_argument("--recorded-engine", action="store_true",
                    help="Run the tools at the paths the manifest recorded, not this "
                         "checkout's (the default rewrites a recorded repo root that is "
                         "not this checkout -- a worktree replaying a main-checkout "
                         "manifest -- onto this checkout)")
    args = ap.parse_args()

    # Record a route trace for each replayed route.py / route_diff.py step
    # (#482), for the run's routing movie below. Default-on; set
    # KICAD_ROUTE_TRACE=0 to skip.
    os.environ.setdefault("KICAD_ROUTE_TRACE", "1")

    remaps = []
    for r in args.remap:
        rule = split_remap(r)
        if rule is None:
            ap.error(f"--remap needs OLD:NEW, got {r!r}")
        old, new = rule
        remaps.append((old, new))
        os.makedirs(new, exist_ok=True)
    dest_dirs = [args.workdir] if args.workdir else [n for _o, n in remaps]

    if args.workdir:
        os.makedirs(args.workdir, exist_ok=True)

    # Provenance: record which checkout produced this replay's outputs. Prefer the
    # workdir (where the boards land), else the timings-out dir, else cwd.
    if not args.dry_run:
        ver_dir = args.workdir or (os.path.dirname(args.timings_out) if args.timings_out else ".") or "."
        ver = write_git_version(ver_dir, REPO)
        print(f"Code under test: {format_version(ver)}  (commit {ver.get('commit')}) "
              f"-> {os.path.join(ver_dir, 'git_version.txt')}")

    cmds = parse_manifest(args.manifest)
    if not cmds:
        print(f"No commands found in {args.manifest}")
        return 1

    print(f"Replaying {len(cmds)} recorded command(s) from {args.manifest}")
    if remaps:
        print("Remaps: " + ", ".join(f"{o} -> {n}" for o, n in remaps))
    with open(args.manifest, encoding="utf-8", errors="replace") as _fh:
        engine = engine_remaps(_fh.read(), remaps, args.recorded_engine)
    if engine:
        print(f"Engine: this checkout's tools ({engine[0][1]}), not the recorded "
              f"{engine[0][0]} (--recorded-engine runs those)")

    # Side files first: a command is judged where it will run (#1776), and a
    # file it names (an --intent) is there only once seeded.
    for d in dest_dirs:
        side = seed_side_files(args.manifest, cmds, d)
        if side:
            print(f"Seeded side-file(s) into {d}: {', '.join(side)}")

    # A command its tool refuses ran nothing in the original run either: it
    # is never replayed, in either mode, and binds no board (#1640). The
    # recorder no longer writes one; an older manifest may still carry it.
    refused = refused_commands(cmds, args.manifest, remaps=remaps,
                               workdir=args.workdir, engine=engine)
    for i, why in sorted(refused.items()):
        print(f"    refused [{i+1}]: {why} -- not replayed")
    live = [c for i, c in enumerate(cmds) if i not in refused]
    refused_writers = {}
    for i, why in sorted(refused.items()):
        _ins, out = board_io(cmds[i][1])
        if out:
            refused_writers[out] = (i + 1, why)

    prune_keep = None
    if not args.verbatim:
        prune_keep, info = compute_prune_keep(cmds, refused=refused)
        dropped = info["dropped"]
        print(f"Pruning to file-dependency chain: running {len(prune_keep)} of "
              f"{len(cmds)} command(s), dropping {len(dropped)} superseded/dead-end "
              f"non-check command(s). Final board: {info['final_board']}")
        # #572 item 3 (pour-terminated chains): a chain whose FINAL board
        # comes from route_planes.py ships a re-pour nobody welds -- the
        # #562 contract puts the weld/oracle in a route step's finalize, so
        # a trailing bare pour can split the fill (ghoul: two fragments
        # meeting at one point, graded 2 GND components) with every in-run
        # verification passing. Warn loudly; the fix is re-recording the
        # chain to end on a route.py step whose --nets cover the plane nets.
        if info.get("final_index") is not None:
            _final_tool = next(
                (os.path.basename(a) for a in cmds[info["final_index"]][1]
                 if a.endswith(".py")), "")
            if _final_tool == "route_planes.py":
                print("WARNING: this chain's final board is produced by a "
                      "bare route_planes.py pour (#572/#562): no later route "
                      "step welds the re-poured fill, so it can ship split "
                      "(a single-point zone kiss grades as disconnected). "
                      "Re-record the chain to end on route.py with the "
                      "plane nets in --nets.")
        _live_idx = [i for i in range(len(cmds)) if i not in refused]
        warn_contamination(live, refused_writers,
                           written={k for k, i in enumerate(_live_idx) if i in prune_keep})
        for i in dropped:
            _ins, out = board_io(cmds[i][1])
            tool = next((os.path.basename(a) for a in cmds[i][1] if a.endswith(".py")), "?")
            print(f"    drop [{i+1}] {tool} -> {out}")
    else:
        # Verbatim replays inherit hole files just the same -- the zynq #315
        # "still broken" verdict came from grading a verbatim replay's tail
        # that descended from a recorded artifact. Warn here too.
        warn_contamination(live, refused_writers)

    # Seed input-only relative boards (e.g. <board>_input.kicad_pcb) into the dest
    # so the first command finds them -- without this the chain breaks (issue: a
    # relative seed file the original run dir had but no recorded command produces).
    for d in dest_dirs:
        seeded = seed_input_boards(args.manifest, live, d)
        if seeded:
            print(f"Seeded input board(s) into {d}: {', '.join(seeded)}")

    # A recorded chain is a chain: its route steps but the last leave what is
    # done once, at the end, to that one, and say so as the autorouter does
    # (KICAD_CHAIN_STEP, docs/deferred-audits.md). They lay what they laid.
    routes = [i for i, (_cwd, argv) in enumerate(cmds)
              if i not in refused and (prune_keep is None or i in prune_keep)
              and not {'--help', '--rails-only'} & set(argv) and any(os.path.basename(a) == 'route.py' for a in argv)]

    failures = 0
    timings = []   # per-command (index, seconds, returncode, argv) for later comparison
    t0 = time.time()
    for i, (cwd, argv) in enumerate(cmds, 1):
        if (i - 1) in refused:
            print(f"[{i}/{len(cmds)}] refused: {' '.join(map(shlex.quote, argv[:3]))} ...")
            continue
        if prune_keep is not None and (i - 1) not in prune_keep:
            print(f"[{i}/{len(cmds)}] prune: {' '.join(map(shlex.quote, argv[:3]))} ...")
            continue
        argv = relocate_moved_scripts(apply_remaps(apply_remaps(argv, remaps), engine))
        # --workdir forces every command into one directory (chains relative outputs
        # correctly); otherwise use the command's recorded cwd, remapped.
        if args.workdir:
            cwd = args.workdir
        else:
            remapped = apply_remaps([cwd], remaps)[0] if cwd else None
            if remaps and cwd and remapped == cwd:
                print(f"    WARNING: cwd {cwd} not covered by --remap; this command will "
                      f"run in (and may overwrite) the original run dir. Use --workdir.")
            cwd = remapped
        # SAFETY GUARD -- silent-clobber prevention. When confinement is intended
        # (--workdir or --remap given), a PRODUCING command's OUTPUT board must land
        # inside an intended destination, never the original recorded run dir. If the
        # remap did not cover the output path -- e.g. the manifest was recorded under a
        # different dir than --set/--remap names (a COPIED or MOVED run dir, whose
        # redo_commands.sh still carries the original absolute paths) -- the write would
        # silently OVERWRITE the original run's boards. Refuse loudly instead of
        # clobbering. Producers have >= 2 .kicad_pcb tokens (in -> out); board_image /
        # check_* name a single read-only board and are exempt.
        _pcbs = [a for a in argv if a.endswith(".kicad_pcb")]
        if dest_dirs and len(_pcbs) >= 2 and not is_check_cmd(argv):
            _out = _pcbs[-1]
            _res = os.path.realpath(_out if os.path.isabs(_out)
                                    else os.path.join(cwd or ".", _out))
            _dests = [os.path.realpath(d) for d in dest_dirs]
            if not any(_res == d or _res.startswith(d + os.sep) for d in _dests):
                sys.exit(
                    f"\nABORT (clobber guard): command {i} would write its output board to\n"
                    f"  {_res}\n"
                    f"which is OUTSIDE the intended destination(s):\n"
                    f"  {chr(10).join('  ' + d for d in _dests)}\n"
                    f"The manifest's baked paths were not covered by --remap (a copied or moved\n"
                    f"run dir?). Pass --remap <the-manifest's-own-recorded-dir>:<dest>, or\n"
                    f"--workdir <dest>. Refusing to overwrite the original run.\n")
        if args.skip_checks and is_check_cmd(argv):
            print(f"[{i}/{len(cmds)}] skip check: {' '.join(map(shlex.quote, argv[:3]))} ...")
            continue
        label = " ".join(shlex.quote(a) for a in argv)
        print(f"[{i}/{len(cmds)}] {label}", flush=True)
        if args.dry_run:
            continue
        if cwd and not os.path.isdir(cwd):
            os.makedirs(cwd, exist_ok=True)
        cmd_t0 = time.time()
        # Per-command USER+SYS CPU via getrusage(RUSAGE_CHILDREN) deltas:
        # commands run serially and each child's whole reaped tree folds into
        # the counter at wait(), so the delta is that command's tree CPU.
        # Wall time is load-confounded (parallel pools, shared cloud hosts);
        # CPU-seconds are the honest cross-run cost metric. Windows has no
        # getrusage, so there the record carries no cpu_seconds at all (its
        # readers default a missing figure, as they do for older timings).
        _ru0 = _resource.getrusage(_resource.RUSAGE_CHILDREN) if _resource else None
        timeout = args.timeout if args.timeout and args.timeout > 0 else None
        # #1302: the recorded env knobs are the child's ENVIRONMENT, not argv.
        env_knobs, run_argv = split_env_prefix(argv)
        chain = {'KICAD_CHAIN_STEP': '1'} if (i - 1) in routes[:-1] else {}
        child_env = {**os.environ, **chain, **env_knobs} if chain or env_knobs else None
        # The prefix wins, as in the shell -- so an A/B arm exporting a knob
        # this step pinned does not reach it. Say so rather than let the arm
        # measure nothing.
        for _k, _v in env_knobs.items():
            if _k in os.environ and os.environ[_k] != _v:
                print(f"    NOTE: the recorded {_k}={_v} overrides this "
                      f"replay's {_k}={os.environ[_k]} for this step")
        rc, peak_kb, timed_out, peak_fp_mb = run_with_peak_rss(
            run_argv, cwd, timeout=timeout, env=child_env)
        cpu_s = None
        if _resource:
            _ru1 = _resource.getrusage(_resource.RUSAGE_CHILDREN)
            cpu_s = (_ru1.ru_utime - _ru0.ru_utime) + (_ru1.ru_stime - _ru0.ru_stime)
        if rc == 0 and not timed_out:
            # A `cp`/`mv` of a board must carry its .kicad_pro (the recorded DRC
            # floor) or the renamed board grades at the looser design default.
            mirror_project_sibling(run_argv, cwd)
        dt = time.time() - cmd_t0
        rec = {"index": i, "seconds": round(dt, 3), "returncode": rc,
               "peak_rss_mb": round(peak_kb / 1024, 1),
               "timed_out": timed_out, "argv": argv}
        if cpu_s is not None:
            rec["cpu_seconds"] = round(cpu_s, 3)
        # peak_footprint_mb (darwin only): the authoritative memory number that
        # captures mimalloc-retained + IOAccelerator-tagged pages RSS misses
        # (issue #419). Omitted on platforms where it's unavailable (0.0).
        if peak_fp_mb:
            rec["peak_footprint_mb"] = round(peak_fp_mb, 1)
        timings.append(rec)
        suffix = f"  exit {rc}" if rc != 0 else ""
        if timed_out:
            suffix = f"  TIMED OUT after {timeout:.0f}s (killed)"
        print(f"    -> {dt:.2f}s" + suffix)
        if rc != 0 or timed_out:
            failures += 1
            # check tools return non-zero when they find issues -- not a real error;
            # a timeout is always a real (non-termination) failure. A check
            # tool that WRITES a board (check_join --keep-staged, #1637)
            # still writes it on a finding, so it failed only when its board
            # was not written.
            real = timed_out or not is_check_cmd(argv)
            if real and not timed_out and _is_check_tool(argv):
                _out = board_io(argv)[1]
                _vals = [a.split("=", 1)[1] if a.startswith("-") and "=" in a else a
                         for a in run_argv]
                _tok = next((v for v in reversed(_vals)
                             if _out and os.path.basename(v) == _out), None)
                _res = (_tok if not _tok or os.path.isabs(_tok)
                        else os.path.join(cwd or ".", _tok))
                real = not (_res and os.path.isfile(_res)
                            and os.path.getmtime(_res) >= cmd_t0 - 1)
            if real:
                print("    (timed out)" if timed_out else "    (non-check command failed)")
            if real and not args.continue_on_error:
                print(f"\nStopping at command {i}; rerun with --continue-on-error to push through.")
                return 2

    total = time.time() - t0
    if prune_keep is not None:
        ran = sum(1 for i in range(1, len(cmds) + 1) if (i - 1) in prune_keep)
        print(f"\nReplayed {ran} of {len(cmds)} command(s) (pruned to the dependency "
              f"chain) in {total:.1f}s ({failures} non-zero exits).")
    else:
        print(f"\nReplayed {len(cmds) - len(refused)} command(s) in {total:.1f}s ({failures} non-zero exits).")
    # Per-command timing breakdown (slowest first) -- comparable across code versions.
    if timings:
        print("Per-command time (slowest first):")
        for t in sorted(timings, key=lambda x: -x["seconds"]):
            tool = next((os.path.basename(a) for a in t["argv"] if a.endswith(".py")), "?")
            fp = t.get("peak_footprint_mb")
            fp_col = f" {fp:7.0f}MBfp" if fp is not None else ""
            print(f"  {t['seconds']:7.2f}s  {t.get('peak_rss_mb', 0):7.0f}MBrss{fp_col}  [{t['index']}] {tool}")
    if args.timings_out:
        with open(args.timings_out, "w") as f:
            json.dump({"manifest": args.manifest, "total_seconds": round(total, 3),
                       "commands": timings}, f, indent=2)
        print(f"Wrote per-command timings to {args.timings_out}")

    # Resolve the FINAL board path (used by the PNG snapshot and validation).
    fb_path = None
    try:
        _keep, _info = compute_prune_keep(cmds, refused=refused)
        fb = _info.get("final_board")
    except Exception:
        fb = None
    if fb:
        base = args.workdir or apply_remaps([cmds[-1][0] or "."], remaps)[0]
        fb_path = fb if os.path.isabs(fb) else os.path.join(base or ".", fb)
        fb_path = apply_remaps([fb_path], remaps)[0]
        if not os.path.isfile(fb_path):
            fb_path = None

    # Final-board snapshot (combined + per-layer PNGs, #296/#424) and the
    # run's routing movie (#482), via the fast geometry renderer (render_run ->
    # route_render, route_movie), replacing the old kicad-cli + headless-Chrome
    # board_layer_images path. Drops <board>.png, <board>_<layer>.png and
    # <rundir>/routing.mp4. Non-fatal.
    if fb_path:
        try:
            from render_run import render_final_snapshot, render_run_movie
            render_final_snapshot(fb_path)
            render_run_movie(os.path.dirname(os.path.abspath(fb_path)))
        except Exception as e:
            print(f"board render/movie skipped ({e})")

    # Parser-parity validation of the FINAL board (the headless twin of the
    # GUI's "Validate PCB Data" button): the pcbnew-built PCBData and the text
    # parse must describe the same board, or the CLI and GUI route different
    # worlds. Non-fatal: a FAIL is a parser bug to file, not a replay failure.
    if not args.skip_validate and fb_path:
        print(f"\nParser-parity validation of final board: {fb_path}")
        try:
            vp = subprocess.run(
                [sys.executable, str(REPO / 'py_tools' / 'validate_pcb_data.py'), fb_path],
                capture_output=True, text=True, timeout=900)
            lines = [l for l in vp.stdout.splitlines()
                     if 'assert' not in l and l.strip()]
            for l in lines[:25]:
                print(f"  {l}")
            if len(lines) > 25:
                print(f"  ... ({len(lines) - 25} more line(s))")
            if vp.returncode != 0:
                print("  WARNING: parser-parity validation FAILED -- one of the "
                      "two parsers mis-models this board; file a parser issue. "
                      "(Not counted as a replay failure.)")
        except Exception as e:
            print(f"  validation skipped ({e})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
