#!/usr/bin/env python3
"""#713: every wall-clock site is registered, and none of them decides an output.

#621 deleted the wall-clock budget facility repo-wide on the rule that no
result may depend on timing -- and left nothing to stop it growing back. Five
sites survived, in four files, because each one LOOKS like reporting: its wrong
answer is silent.

This is the change detector that was missing. It censuses every clock site in
the engine directories and requires each FILE to be registered with a category
and the reason it may exist. An unregistered file fails the gate; a file
registered `reporting` whose clock reaches a comparison fails; a registry entry
naming a file with no clock left fails, so the list cannot rot into folklore.

Cheap by construction -- AST and regex, no subprocess, no board, ~4 s over
~250 files -- so it belongs in the fast loop where a new site is caught immediately
rather than 900 s later. Modelled on tests/test_process_order_determinism.py,
which guards the sibling class (results that depend on process history), and on
tests/test_718_static_test_hygiene.py for the shape.

Docstrings and comments are stripped before matching. Prose quoting a clock has
satisfied a source-grep gate in this repo before, and this file's own first run
flagged `clearance_ledger.py` for the word "monotonic" in a sentence.

THE CATEGORIES. The distinction that matters is not "is there a clock" but
"what does the clock decide":

  reporting      accumulates or prints elapsed time. Must NEVER reach a
                 comparison -- that is the shape all five #713 survivors had.
  throttle       a clock decides only how OFTEN a message is emitted. It
                 compares, legitimately; what it cannot change is any output.
  record         a timestamp written into a ledger row, as data.
  time_claim     a claim ABOUT time (an out-of-order ledger warning). The one
                 thing a clock is entitled to decide.
  hang_detector  a timeout on an EXTERNAL child or a thread join. Legitimate:
                 without it a hung child hangs the run forever. Its expiry
                 must yield a NAMED, non-passing verdict -- never a bare None
                 a caller reads as "unavailable", which is #713 items 3 and 4.
  harness        a driver that shells our own tools under a bound. Not an
                 engine decision; the bound belongs to the harness, which is
                 #621's stated position ("that is now the killing harness's
                 problem").
"""
import ast
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIRS = ('py_router', 'py_placer', 'py_tools', 'kicad_routing_plugin')

REGISTRY = {
    # --- hang detectors on external children -------------------------------
    'py_router/kicad_oracle.py': (
        'hang_detector',
        'ORACLE_DRC_TIMEOUT on the kicad-cli DRC child. Its expiry is a NAMED '
        'verdict -- the leg reports available/reason/why -- and the memo of it '
        'is CALL-SCOPED, so no answer crosses a call boundary (#713 item 3).'),
    'py_router/kicad_exact_fill.py': (
        'hang_detector',
        'EXACT_FILL_TIMEOUT on the pcbnew ZONE_FILLER child, plus a 120 s '
        'probe of a candidate interpreter. The expiry returns '
        'RefillStatus(timeout), distinct from the four other causes that used '
        'to share one bare None (#713 item 4).'),
    'py_router/closing_grade.py': (
        'hang_detector',
        'ORACLE_DRC_TIMEOUT on the kicad-cli DRC child that says what a routed '
        'board is by the rules it came with (#2244). Its expiry is named: our '
        'own check answers instead, and the line says that KiCad gave no '
        'answer. Asked of the finished board, so no copper depends on it.'),
    'py_tools/kicad_unconnected.py': (
        'hang_detector',
        'kicad-cli DRC child. Expiry returns an explicit error string and the '
        'CLI exits 3 -- a refusal, never a clean verdict.'),
    'py_tools/fill_for_delivery.py': (
        'hang_detector',
        'Two external children (#910): the kicad-cli DRC used for the '
        'before/after unconnected line, and EXACT_FILL_TIMEOUT forwarded to '
        "kicad_exact_fill's ZONE_FILLER child (`--timeout` overrides it). "
        'Neither expiry can change the deliverable: the DRC one returns None '
        'and the before/after line is simply not printed, and the fill one '
        'returns RefillStatus(timeout), which is a REFUSAL -- the board is '
        'not written and the run says so.'),
    'py_placer/placement/heights.py': (
        'hang_detector',
        'EXPORT_TIMEOUT_S on the kicad-cli GLB export child that measures part '
        'heights (#1443). Expiry is NAMED in the run\'s heights line ("the 3D '
        'export timed out after N s: heights from IPC names only") and is '
        'never cached, so the next run measures again.'),
    'py_router/model_export.py': (
        'hang_detector',
        'a 60 s bound on the `kicad-cli version` child; expiry reads "?", '
        'which only labels the staged export and decides nothing.'),
    'kicad_routing_plugin/deps_check.py': (
        'hang_detector',
        'pip/import probes of an external toolchain, plus a worker join.'),
    'kicad_routing_plugin/ai_gui.py': (
        'hang_detector', 'a stderr reader thread join.'),
    'kicad_routing_plugin/ai_plan.py': (
        'hang_detector', 'worker thread joins on plan cancellation.'),

    # --- harness drivers ----------------------------------------------------
    'py_router/headless_plan.py': (
        'harness',
        'executes a GUI plan step by step through the real plugin for the '
        'parity harnesses. The bound is the harness\'s, not an engine '
        'decision; it also prints per-step elapsed.'),
    'py_router/run_plan.py': (
        'harness', 'the CLI front for headless_plan; forwards its bound.'),

    # --- throttles: a clock decides only how often something PRINTS ---------
    'py_router/obstacle_map.py': (
        'throttle',
        'a ~5 s log throttle and a 0.25 s progress-callback throttle, so a '
        'minutes-long build is visibly progressing. Its own docstring: '
        '"Reporting only: the map contents are untouched."'),
    'py_router/setup_clock.py': (
        'throttle',
        "batch_route's setup stage timer: a 1 s threshold decides only "
        'whether a stage\'s time is PRINTED; nothing it reads reaches a '
        'routing decision.'),
    'kicad_routing_plugin/gui_utils.py': (
        'throttle',
        'a 0.05 s UI repaint throttle so a fast per-ball burst costs a '
        'bounded number of event-loop turns, and the stage clock: the seconds '
        'a running tab\'s status line has been unchanged, shown after it.'),
    'py_router/progress_stages.py': (
        'throttle',
        'a 0.25 s progress throttle: a clock decides only how often a stage\'s '
        'report reaches the callback, or prints as a KRT_PROGRESS line; '
        'nothing it reads reaches a routing decision.'),
    'py_router/step_times.py': (
        'throttle',
        'what each printed line cost, written to a file beside the log: a 30 s '
        'threshold decides only when a line says which function a quiet step '
        'is in; nothing it reads reaches a routing decision.'),

    # --- records: a timestamp stored as data --------------------------------
    'py_placer/board_store.py': ('record', 'ledger row timestamp'),
    'py_router/cmd_timing.py': (
        'record',
        'reads NO clock: it reports the t_start / t_end / wall_s that '
        'tests/stress/tee_cmd.py recorded into cmd_timing.jsonl, as data. '
        'Discovery matches only the words "time (" inside two of its report '
        'strings ("Tool time (sum of wall_s)", "Total run time (first ...").'),
    'py_router/redo_record.py': (
        'record', 'wall seconds recorded into the redo manifest row'),
    'py_placer/placement/run_record.py': (
        'record', "each placement step's time stamp in placement_manifest.json "
        "(#1486), as data; the replay reads no clock"),
    'py_tools/repo_metrics.py': (
        'record',
        'the COLLECTION DATE of a metrics snapshot: `_today()` keys the '
        'snapshot and defaults `meta.last_collected`, and the collection TIME '
        'is stored in `release_times.json` as data. It does reach one '
        'decision -- which snapshots `thin_snapshots` keeps -- but that takes '
        '`today` as a parameter and only falls back to the clock when the '
        'caller passes none, so the arithmetic is testable without one. '
        'Nothing measures a DURATION: the file declares no timeout or '
        'threshold constant and never compares an elapsed time to a limit '
        '(the date maths in `reign_downloads`, `weekly_rollup` and '
        '`collect_pcm_listings` reads stamps out of the collected DATA, not '
        'off the clock).'),

    'py_placer/place_simple.py': (
        'reporting',
        'setup and anneal wall seconds, printed and written to the report and '
        "JSON_SUMMARY's `seconds`; nothing compares them."),
    'py_placer/placement/simple_anneal.py': (
        'reporting',
        "the anneal's `seconds` and `loop_seconds`, returned to place_simple "
        'for its report. The `seconds=` budget that stopped the move loop on '
        'wall time (no caller passed it) is gone, so the move count alone '
        'ends the loop.'),
    'py_placer/judge_seeds.py': (
        'reporting',
        'per-seed route exit time in the judge log and the whole judge\'s '
        "`seconds` in its result; the ranking reads no clock."),

    # --- a claim about time itself ------------------------------------------
    'py_placer/converge.py': (
        'time_claim',
        'the ledger BACK-FILL warning compares two recorded timestamps to say '
        'the entries are out of order. It changes no output; it is a claim '
        'ABOUT time, which is the one thing a clock may decide.'),

    # --- reporting only: elapsed accumulated or printed ---------------------
    'py_router/route.py': ('reporting', 'phase timing prints'),
    'py_placer/placement/decap_repair.py': (
        'reporting', "the repair's elapsed seconds in its record (#1382)"),
    'py_placer/placement/escape_flow.py': (
        'reporting', "a part's flow seconds in its result and the "
        "check_reachability --part line (#1817); the flow reads no clock"),
    'py_tools/board_score.py': ('reporting', "per-tool wall seconds, SCORE_JSON "
                                "tool_seconds (#1202)"),
    'py_tools/trial_power_crossing.py': (
        'reporting', "a trial's solve_seconds and elapsed_seconds in its "
        "report.json rows (#2186); no clock decides a trial"),
    'py_router/route_diff.py': ('reporting', 'phase timing prints'),
    'py_router/cli_banner.py': (
        'reporting', "the CLI's whole-run `Wall time:` line before EXIT="),
    'py_router/plan_together.py': (
        'reporting', "the plan's elapsed seconds in its round and summary lines and its "
        "record's `seconds`, which nothing compares"),
    'py_router/qfn_fanout/lattice_method.py': (
        'reporting', "a part's `secs` and `lattice_secs` on its QFN_FANOUT_PATH line and in "
        "JSON_SUMMARY's fanout_paths; nothing compares them"),
    'py_router/net_rescue.py': ('reporting', "per-net timing and summary['time']"),
    'py_router/pour_guard.py': (
        'reporting', "PourSplitCheck's `secs`, the time its pour checks took: "
        "the smoothing prints it (`pour check N s`) and returns it in its "
        "stats as `pour_check_s`; nothing compares it"),
    'py_router/pour_cut_exchange.py': (
        'reporting', "repair_cut_pieces' `time`, its elapsed seconds in "
        "JSON_SUMMARY's `pour_cut_exchange` entry; nothing compares it"),
    'py_router/phase3_routing.py': ('reporting', 'stats.total_time'),
    'py_router/plane_fragility.py': ('reporting', 'refresh_s accumulator'),
    'py_router/plane_obstacle_builder.py': ('reporting', 'per-stage timing prints'),
    'py_router/diff_pair_loop.py': ('reporting', 'loop timing'),
    'py_router/reroute_loop.py': ('reporting', 'loop timing'),
    'py_router/single_ended_loop.py': ('reporting', 'loop timing'),
    'py_router/single_ended_routing.py': ('reporting', 'tap-phase timing'),
    'kicad_routing_plugin/placement_gui.py': (
        'throttle',
        'elapsed in the status line, plus a QUIET_AFTER_S comparison that '
        'decides whether to append "(last agent event Nm ago)" to that '
        'string. A display decision, not an output one -- and it is here as a '
        'throttle rather than as reporting because this gate flagged the '
        'comparison and the honest answer was to reclassify it, not to widen '
        'the reporting rule.'),
    'kicad_routing_plugin/swig_gui.py': (
        'throttle', 'wall_time reported after a routing run, and how often the '
        "net list's connectivity check gives the window its turn"),
    'kicad_routing_plugin/about_tab.py': (
        'throttle',
        "the Donate button's shimmer (#1080): time.monotonic() gives the "
        'animation phase, which decides only where the highlight band is '
        'painted and whether a frame is repainted. It reaches no routing, '
        'placement or report output.'),
    'py_router/plane_region_connector.py': (
        'reporting',
        '_total_route_time, via `import time as _time`. Invisible to the '
        'first discovery regex, whose \\b before `time.time` is killed by the '
        'leading underscore.'),
    'py_router/history_congestion.py': (
        'reporting',
        'record_s / rows_s, via `from time import perf_counter as _perf`. '
        'Invisible to the first discovery regex, and its ACCUMULATORS are '
        '`+=`, which the comparison visitor also could not see.'),

    # --- the hang detector the first census could not see -------------------
    'py_router/ui_thread.py': (
        'hang_detector',
        'SAVE_BOARD_UI_TIMEOUT_S = 120 on `done.wait(timeout_s)`, marshalling '
        'a SaveBoard onto the wx main thread (#688). The timeout is passed '
        'POSITIONALLY, so `timeout=` never matched it. Its expiry used to '
        'return a bare False a caller could not tell from a wx save '
        'exception -- the shape this category exists to forbid; #828 added '
        'save_board_on_ui_thread_ex, whose SaveStatus names `timeout` '
        '(this machine, this moment) apart from `save_failed` (this board), '
        'and both callers now branch on it. tests/test_828_ui_thread_save_'
        'status.py pins the three arms wx-free.'),

    # --- filesystem timestamps, not our elapsed time ------------------------
    'py_router/net_queries.py': (
        'file_mtime',
        'multipad_unconnected_to_route keys its cache of a board\'s jumper '
        'declarations on (path, os.path.getmtime) so a re-saved board is read '
        'afresh (#1405); the mtime decides only whether the file is re-read'),
    'py_router/list_nets.py': (
        'file_mtime',
        'keys the names of a board\'s nets, read to tell what its ordinary '
        'nets are asked, on (path, os.path.getmtime) of the board and its '
        'project; the mtime decides only whether the board is read again'),
    'py_router/check_drc.py': (
        'file_mtime',
        'keys its memos of a board\'s sibling .kicad_dru / .kicad_pro on '
        '(path, os.path.getmtime) so a re-saved file is read afresh (#1853 '
        'board_design_rules, #1869 recorded lanes); the mtime decides only '
        'whether the file is re-read'),
    'py_router/kicad_parser.py': (
        'file_mtime',
        'the folder of parses that the processes of a run share is bounded: '
        'the files nobody read for the longest go. A parse that is gone is '
        'made again, to the same result.'),
    'py_router/dru_load.py': (
        'file_mtime',
        'keys its on-disk cache of `kicad-cli version` on the binary\'s '
        '(realpath, size, st_mtime_ns) so an upgraded kicad-cli is asked '
        'afresh (#1852); the mtime decides only whether the version is '
        're-read, and the answer is disclosure only'),
    'py_router/route_planes.py': (
        'file_mtime',
        'compares the output file st_mtime before/after to detect that a '
        'post-pass rewrote it'),
    'kicad_routing_plugin/placement_run.py': (
        'file_mtime',
        'strftime run-directory name, and picks the newest artifact by mtime'),
    'py_router/tool_records.py': (
        'file_mtime',
        'caches each board/project namespace on its (st_mtime_ns, size, inode) '
        'stamp, and compares that mtime with time.time_ns() to tell a stamp '
        'too young to vouch for the content (#2051: two same-size writes in '
        'one mtime tick): such an entry is re-checked against a content '
        'digest. The clock decides only whether the file is re-hashed, never '
        'what is read'),
    'py_router/route_movie.py': (
        'file_mtime',
        'orders a run directory\'s boards by os.path.getmtime (then name) '
        'only when neither a redo manifest nor step numbers give the chain '
        'order; discovery matches `getmtime(`.'),

    # --- the autorouter and its tab -----------------------------------------
    'py_router/autoroute.py': (
        'record',
        "each AUTOROUTE_STEP event's `t` timestamp and each step's and the "
        "run's `seconds`, as data in its event lines and plan.json. Which "
        'pass ships is decided by its grade (open nets, then real DRC), '
        'never by a clock.'),
    'kicad_routing_plugin/autoroute_gui.py': (
        'hang_detector',
        'elapsed time shown in the step rows and the status, and the pause '
        "between two reads of a running step's progress. (Stop is child_run's.)"),

    'kicad_routing_plugin/child_run.py': (
        'hang_detector',
        'stop_tree sends SIGTERM to a CLI child and all it started and, 3 s '
        'later, SIGKILL to whatever is left; the run then reads Stopped with '
        'no result to apply.'),
    'kicad_routing_plugin/bus_gui.py': (
        'hang_detector',
        "the Bus tab: a --find child killed for a plan step's run is waited "
        'for 5 s at most (_abort_child) and its state cleared; the rest is '
        "elapsed time shown in the rows and the status. The step's result is "
        'its own exit and output, never a clock.'),
    'kicad_routing_plugin/fanout_gui.py': (
        'hang_detector',
        "the Fanout tab's QFN lattice option probes its python in a child "
        '(qfn_lattice_run.PROBE) under a 180 s timeout; its expiry reads the '
        'python as not ready, named, and the lattice does not run. The run\'s '
        'result is the child\'s own exit and output, never a clock.'),

    # --- an event-loop yield ------------------------------------------------
    'kicad_routing_plugin/differential_gui.py': (
        'reporting', "the run's wall_time shown after a routing run (#1780)"),
    'kicad_routing_plugin/labels_gui.py': (
        'throttle', "time.sleep(0.01) in Beautify Labels' progress callback, "
        'yielding to the wx event loop so the bar paints'),

    # --- no clock at all ----------------------------------------------------
    'py_router/routing_common.py': (
        'unused_import',
        'a bare `import time` with no call anywhere; every other "time" here '
        'is time_matching, a propagation delay, which is physics not a clock'),
}

#: Categories whose clock may legitimately reach a comparison.
MAY_COMPARE = {'throttle', 'time_claim', 'hang_detector', 'harness', 'record',
               'file_mtime', 'unused_import'}

#: A clock CALL, as opposed to a mere import or a constant. Used to hold the
#: `unused_import` category honest: a file registered that way must contain no
#: call at all, or the registration is a lie the moment someone uses it.
_CLOCK_CALL = re.compile(
    r'(?:\w*\.)?(?:time|monotonic|perf_counter|process_time)\s*\(')

#: DISCOVERY. Deliberately looser than it looks like it needs to be, because
#: the first version missed three real files and an adversarial review found
#: them, not this gate:
#:
#:   `_time.time()`      -- `\btime\.time` does not match: the leading
#:                          underscore kills the word boundary
#:                          (plane_region_connector.py)
#:   `_perf()` after `from time import perf_counter as _perf`
#:                       -- the call site carries none of the real names
#:                          (history_congestion.py)
#:   `done.wait(timeout_s)` -- a timeout passed POSITIONALLY, with a 120 s
#:                          constant beside it (ui_thread.py, a live hang
#:                          detector whose expiry returns a bare False)
#:
#: The alias fix that shipped first went into the AST visitor, which only ever
#: runs on files DISCOVERY already found -- so it could not have caught the
#: third of those. Discovery is the layer that has to be generous; the
#: registry is where precision belongs.
_CLOCK = re.compile(
    # a clock call, however the module or function was aliased
    r'(?:\w*\.)?(?:time|monotonic|perf_counter|process_time)\s*\(|'
    # any import OF a clock, which is what an alias must go through
    r'from\s+time\s+import|'
    r'\bimport\s+time\b|'
    # a timeout, by keyword or as a named constant, and the exception
    r'\btimeout\w*\s*=|'
    r'\b[A-Z_]*TIMEOUT[A-Z_]*\b|'
    r'\bTimeoutExpired\b|'
    # the other stdlib clocks, so a future site cannot arrive unseen
    r'\bdatetime\.now\s*\(|\bsignal\.alarm\s*\(|\bthreading\.Timer\b|'
    r'\basyncio\.wait_for\b|\bsettimeout\s*\(')

passed = failed = 0


def check(name, ok, detail=''):
    global passed, failed
    passed += bool(ok)
    failed += not ok
    print(f"  {'OK  ' if ok else 'FAIL'} {name}{(' -- ' + detail) if detail else ''}")


def _strip_prose(src):
    """Source with comments and every docstring removed.

    Both matter. A comment quoting a clock and a docstring SENTENCE containing
    the word "monotonic" both produced false positives on this file's first
    run, and a gate that can be satisfied by prose is not a gate.
    """
    try:
        tree = ast.parse(src)
    except SyntaxError:
        return '\n'.join(l.split('#')[0] for l in src.splitlines())
    doc_lines = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef,
                             ast.ClassDef)):
            body = getattr(node, 'body', None)
            if (body and isinstance(body[0], ast.Expr)
                    and isinstance(body[0].value, ast.Constant)
                    and isinstance(body[0].value.value, str)):
                d = body[0]
                doc_lines.update(range(d.lineno, (d.end_lineno or d.lineno) + 1))
    out = []
    for i, line in enumerate(src.splitlines(), 1):
        out.append('' if i in doc_lines else line.split('#')[0])
    return '\n'.join(out)


def _py_files():
    for d in DIRS:
        for base, dirs, files in os.walk(os.path.join(ROOT, d)):
            dirs[:] = [x for x in dirs if x != '__pycache__']
            for f in sorted(files):
                if f.endswith('.py'):
                    p = os.path.join(base, f)
                    yield os.path.relpath(p, ROOT).replace(os.sep, '/'), p


# Every file read and stripped ONCE. The first version re-walked the tree for
# each removed-flag check and cost 14.6 s, while its own docstring claimed
# "well under a second" -- a false claim in the gate that exists to stop false
# claims.
SOURCES = {}
for _rel, _path in _py_files():
    with open(_path, encoding='utf-8') as _f:
        _raw = _f.read()
    SOURCES[_rel] = (_raw, _strip_prose(_raw))

found = {rel: raw for rel, (raw, code) in SOURCES.items()
         if _CLOCK.search(code)}

print(f"--- {len(found)} file(s) carry a clock; every one must be registered")
_unregistered = sorted(set(found) - set(REGISTRY))
check("no unregistered wall-clock site in the engine directories",
      not _unregistered,
      "register it with a category and a reason, or remove it: "
      + ', '.join(_unregistered))
_stale = sorted(set(REGISTRY) - set(found))
check("no REGISTRY entry names a file whose clock is gone",
      not _stale, "stale: " + ', '.join(_stale))
check("every registration carries a reason, not just a category",
      all(len(v) == 2 and v[1].strip() for v in REGISTRY.values()))
check("every category is one of the declared ones",
      all(v[0] in (MAY_COMPARE | {'reporting'}) for v in REGISTRY.values()),
      str(sorted({v[0] for v in REGISTRY.values()})))

print("\n--- a reporting-only clock never reaches a decision")


class _Decides(ast.NodeVisitor):
    """Does a clock READING flow into a comparison?

    Narrow on purpose: it flags a Compare whose operand is a clock call, or a
    name assigned from one, or an arithmetic expression over either. That is
    the shape all five #713 survivors had (`spent > budget`, `now - t0 > x`).
    """

    #: The clock functions, by their real names.
    _FUNCS = ('time', 'monotonic', 'perf_counter')

    def __init__(self):
        self.clock_names = set()
        #: Local names bound to a clock function by an import alias.
        self.aliases = set()
        #: Module aliases: `import time as t` -> t.monotonic() is a clock.
        self.modules = {'time'}
        self.hits = []

    def visit_ImportFrom(self, node):
        if node.module == 'time':
            for a in node.names:
                if a.name in self._FUNCS:
                    self.aliases.add(a.asname or a.name)
        self.generic_visit(node)

    def visit_Import(self, node):
        for a in node.names:
            if a.name == 'time':
                self.modules.add(a.asname or a.name)
        self.generic_visit(node)

    def _is_clock(self, node):
        if isinstance(node, ast.Call):
            f = node.func
            if isinstance(f, ast.Attribute):
                # `time.monotonic()`, and `t.monotonic()` after an alias.
                base = f.value.id if isinstance(f.value, ast.Name) else ''
                return f.attr in self._FUNCS and (base in self.modules
                                                  or base == '')
            if isinstance(f, ast.Name):
                # A bare call: the real name, or an import alias for it.
                # `from time import monotonic as _mono` evaded the first
                # version of this check entirely, and an aliased import is
                # exactly how an absence guard has been dodged here before.
                return f.id in self._FUNCS or f.id in self.aliases
            return False
        if isinstance(node, ast.Name):
            return node.id in self.clock_names
        if isinstance(node, ast.BinOp):
            return self._is_clock(node.left) or self._is_clock(node.right)
        if isinstance(node, ast.Subscript):
            return self._is_clock(node.value)
        return False

    def _bind(self, target):
        if isinstance(target, ast.Name):
            self.clock_names.add(target.id)
        elif isinstance(target, ast.Subscript) and isinstance(target.value,
                                                              ast.Name):
            self.clock_names.add(target.value.id)
        elif isinstance(target, ast.Attribute):
            self.clock_names.add(target.attr)

    def visit_Assign(self, node):
        if self._is_clock(node.value):
            for t in node.targets:
                self._bind(t)
        self.generic_visit(node)

    def visit_AnnAssign(self, node):
        if node.value is not None and self._is_clock(node.value):
            self._bind(node.target)
        self.generic_visit(node)

    def visit_AugAssign(self, node):
        """`spent += time.time() - t0` -- the ACCUMULATOR shape.

        This is the literal definition of the `reporting` category, and the
        first version of this visitor could not see it: only `visit_Assign`
        bound clock names, so `spent` was never a clock and `if spent >
        budget` was invisible. `history_congestion.record_s` and
        `plane_fragility.refresh_s` are both live `+=` accumulators.
        """
        if self._is_clock(node.value):
            self._bind(node.target)
        self.generic_visit(node)

    def visit_Compare(self, node):
        if self._is_clock(node.left) or any(self._is_clock(c)
                                            for c in node.comparators):
            self.hits.append(node.lineno)
        self.generic_visit(node)


_checked = 0
for rel, src in sorted(found.items()):
    cat = REGISTRY.get(rel, ('', ''))[0]
    if cat != 'reporting':
        continue
    _checked += 1
    v = _Decides()
    v.visit(ast.parse(src))
    check(f"{rel}: no clock reaches a comparison", not v.hits,
          f"lines {v.hits} -- if this is a throttle, register it as one")
check("the reporting check actually ran on the reporting files",
      _checked >= 10, f"{_checked} file(s) checked")

for rel, (cat, _why) in sorted(REGISTRY.items()):
    if cat == 'unused_import':
        check(f"{rel}: registered as an unused import, and really has no call",
              not _CLOCK_CALL.search(SOURCES[rel][1]),
              "the registration stops being true the moment someone uses it")

print("\n--- the deleted budgets stay deleted")
_GONE = {
    '--deadline': 'the #621 facility',
    '--plane-score-budget': '#713 item 1: it picked the winning candidate',
    '--route-timeout': '#713 item 2: it erased a probe verdict',
}
# `add_argument\s*\(` then the flag anywhere in the call, not the two literal
# spellings the first version matched: `add_argument(` followed by a newline is
# the prevailing style at 5 sites in these directories, and
# `add_argument( "--flag"` with a space evaded it too. The repo already ships
# this idiom in tests/test_doc_flag_liveness.py.
_ADD_ARG_CALL = re.compile(r'add_argument\s*\(')


def _flag_is_registered(code, flag):
    """Does any add_argument(...) call in `code` name `flag`?"""
    for m in _ADD_ARG_CALL.finditer(code):
        depth, i = 0, m.end() - 1
        while i < len(code):
            if code[i] == '(':
                depth += 1
            elif code[i] == ')':
                depth -= 1
                if depth == 0:
                    break
            i += 1
        if flag in code[m.end():i]:
            return True
    return False


for flag, why in _GONE.items():
    live = [rel for rel, (_raw, code) in SOURCES.items()
            if _flag_is_registered(code, flag)]
    check(f"{flag} is not re-added ({why})", not live, ', '.join(live))

check("no wall-clock budget env knob",
      'KRT_DEADLINE' not in open(os.path.join(ROOT, 'py_router',
                                              'env_knobs.py'),
                                 encoding='utf-8').read())

print(f"\n{passed}/{passed + failed} checks passed")
sys.exit(1 if failed else 0)
