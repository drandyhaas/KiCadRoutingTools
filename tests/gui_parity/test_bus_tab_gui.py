#!/usr/bin/env python3
"""The Bus tab (kicad_routing_plugin/bus_gui.py) against awx/route_bus.py run by the CLI.

The tab runs the bus step as a CHILD PROCESS on a snapshot of the open board, follows its events file, and "Apply
Result to Board" makes the open board match its output (result_apply). This gate drives the REAL tab on a REAL
headless RoutingDialog (nothing mocked but the confirmation box) on a small synthetic bus -- a 12-net pair of ball
arrays on four copper layers, awx/synth_bus.py, about 30 s a run -- and checks:

  layout    the main notebook's pages are tab_names.MAIN_PAGES, "Bus" right after "Fanout"
  python    the tab probes the step's python in a child: one that runs the step is "ready"; the plugin's own is
            reported with the reason it is not, where it is not (the step needs OR-Tools; its source needs a newer
            Python), and with the field empty a ready python3 on PATH is offered (Use It)
  install   Install OR-Tools REFUSES the plugin's own python, naming the protobuf clash with kicad-python, and runs
            no pip; for a separate python it asks first, naming that python, and a No runs no pip
  find      --find at the shared sizes lists the bus (SD1 -> SU1, 12 nets) checked, and the run then names none
  run       the tab's command is the CLI's command, argument for argument, and with REDO_MANIFEST in KiCad's
            environment the child records that command in it, as the CLI does; the events file the step writes fills
            the tab's rows (the group, its stages, the bus and its stages) and its gauges end full; the run's
            output grades as the CLI's own run of that command does -- the step's summary grade, check_connected
            and check_drc on both outputs, the bus's vias and copper
  apply     after Apply the live board, saved, grades as the CLI's output; its lanes are KiCad-locked and the bus
            nets protected in its records, as the CLI's output has them
  plan      a one-step AI plan, {"action": "bus", "params": {...}}, run by the real PlanExecutor: it drives the tab,
            waits for the child, applies, and the step is "done" -- the same command, the same grade
  stop      Stop mid-run ends the child and its stages, says so, and arms no Apply
  snapshot  the step runs on the LIVE board, not its file: an unsaved edit on the open board is in the snapshot

ipc-migration: the plugin reaches the open board only through kicad_ipc_adapter, so the live board here is the
fake-IPC board (tests/gui_parity/fake_ipc_board.py) -- a kipy Board stand-in over a COPY of the input that every
commit is written back to -- and KICAD_API_SOCKET and KICAD_API_TOKEN are set in this process as KiCad sets them
for an IPC plugin, so child_run.snapshot_board takes its live-board branch (kipy's save_as, served by the fake) as
it does in KiCad, and the child inherits them as it does there.
It proves everything above the socket, not KiCad's own handling of the commit. Where the SWIG gate read pcbnew:
  - "the live board, saved" is the fake's save_as (kipy's SaveCopyOfDocument, project included), not SaveBoard;
  - the fake writes no `(locked yes)` for the tracks and vias a commit adds, so the Apply's LOCKS are read off the
    kipy items it committed (kicad_parser.kipy_locked, what KiCad is told), and the saved file's own lock count is
    printed, not asserted;
  - the plan arm's fresh board is a fresh fake over a fresh copy of the input, not a second pcbnew.LoadBoard;
  - the snapshot and install arms are this branch's: main's snapshot is pcbnew.GetBoard() saved in-process, and
    main installs OR-Tools into KiCad's own python, which the IPC tab refuses.
Against a REAL KiCad (the api-server lane) the locks are read off the file it saves, and the records off the open
board's own project, where the plugin writes them: KiCad's copy of the project has none of them.
No arm of the SWIG gate is dropped.

Needs KiCad python (wx + kipy) for the dialog, and a python with OR-Tools for the step (--python, else
$KRT_BUS_PYTHON, else the first python3 on PATH that runs it) -- the plugin's own python never holds OR-Tools under
IPC (its protobuf clashes with kicad-python's). Re-execs into KiCad's python like its siblings; exits 77 with a
SKIP: reason when either is missing -- never 0.

    python3 tests/gui_parity/test_bus_tab_gui.py [--keep DIR] [--python PY] [--arms a,b,...]

--arms runs a subset (for a negative control): apply implies run, run implies find; layout, python and install
always run. A subset that passes says PARTIAL in its verdict.
"""
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from kicad_locate import path_version_key  # noqa: E402
del sys.path[0]
KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3",
    "/usr/bin/python3",
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"), key=path_version_key, reverse=True),
]
SCRIPT = os.path.join(REPO, 'awx', 'route_bus.py')
SIZES = ['--clearance-ceiling', '0.1', '--track-width', '0.1', '--via-size', '0.35', '--via-drill', '0.15']
RUN_TIMEOUT = 1800
ALL_ARMS = ('find', 'run', 'apply', 'plan', 'stop', 'snapshot')
# What KiCad puts in an IPC plugin's environment (the socket and the session's token); child_run.snapshot_board
# reads the socket to snapshot the live board.
FAKE_IPC_ENV = {'KICAD_API_SOCKET': 'ipc:///krt-fake-ipc-board (tests/gui_parity/fake_ipc_board.py)',
                'KICAD_API_TOKEN': 'krt-fake-ipc-token'}
# The unsaved edit of the snapshot arm: a no-net via of a size nothing else on the board has.
MARK_SIZE, MARK_DRILL = 0.777, 0.333
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def _reexec_into_kicad():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import wx, kipy'], capture_output=True).returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print("SKIP: no python with wx + kipy found (this gate needs KiCad's, with kicad-python installed)")
    sys.exit(77)


def _arg(flag):
    return sys.argv[sys.argv.index(flag) + 1] if flag in sys.argv else None


def arms():
    """The arms to run: every one, or --arms' with what each needs."""
    a = _arg('--arms')
    if not a:
        return set(ALL_ARMS)
    want = {x.strip() for x in a.split(',') if x.strip()}
    bad = want - set(ALL_ARMS) - {'layout', 'python', 'install'}
    if bad:
        raise SystemExit(f"--arms: unknown arm(s) {sorted(bad)}; arms are {', '.join(ALL_ARMS)}")
    if 'apply' in want:
        want.add('run')
    if 'run' in want:
        want.add('find')
    return want & set(ALL_ARMS)


def step_python():
    """A python that runs the bus step (route_bus.py parses under it, OR-Tools and the Rust router load), or None"""
    sys.path.insert(0, REPO)
    from kicad_routing_plugin import bus_progress as bp
    cands = [_arg('--python'), os.environ.get('KRT_BUS_PYTHON'), shutil.which('python3'), shutil.which('python')]
    for c in cands:
        if not c or not os.path.exists(c):
            continue
        r = subprocess.run(bp.probe_argv(c), capture_output=True, text=True, timeout=180,
                           env={k: v for k, v in os.environ.items() if k not in ('PYTHONHOME', 'PYTHONPATH')})
        if r.returncode == 0 and 'OK' in r.stdout.split():
            return c
    return None


def summary_grade(out):
    """(the step's status, [(bus, its grade line's numbers)], the group's grade) from OUT's summary"""
    import re
    work = out[:-len('.kicad_pcb')] + '.bus'
    s = json.load(open(os.path.join(work, 'summary.json'), encoding='utf-8'))
    buses = []
    for b in s.get('buses') or []:
        g = b.get('grade') or ''
        on = g.split('| on the board:', 1)[-1]
        nums = {k: v for k, v in re.findall(r'(lanes|vias|copper|connected|drc)=(\S+)', on)}
        lanes = re.search(r'lanes=(\S+)', g)
        buses.append((f"{b['src']}:{b['dest']}", lanes.group(1) if lanes else None,
                      {k: nums.get(k) for k in ('vias', 'copper', 'connected', 'drc')}))
    gj = json.load(open(b['group'], encoding='utf-8')).get('grade') if s.get('buses') else None
    group = (len(gj['open']), gj['drc']['n'], len(gj['walled']['walled'])) if gj else None
    return s.get('exit'), buses, group


def grade(board):
    """(check_connected issue nets, check_drc violations) of BOARD at its own project's floors, each checker a
    fresh process of this (KiCad's) python"""
    env = dict(os.environ, KICAD_NO_GRADE_RECONCILE='1')
    for k in FAKE_IPC_ENV:
        env.pop(k, None)
    probe = ("import contextlib, io, json, sys\n"
             "sys.path.insert(0, sys.argv[1])\n"
             "from check_connected import run_connectivity_check\n"
             "with contextlib.redirect_stdout(io.StringIO()):\n"
             "    issues = run_connectivity_check(sys.argv[2], quiet=True)\n"
             "print('ISSUES: ' + json.dumps(sorted(str(i.get('net_name')) for i in issues)))\n")
    r = subprocess.run([sys.executable, '-X', 'utf8', '-c', probe, os.path.join(REPO, 'py_router'), board],
                       capture_output=True, text=True, env=env)
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('ISSUES: ')), None)
    if r.returncode or line is None:
        raise AssertionError(f"BROKEN TEST: check_connected failed on {board}:\n{r.stdout[-1500:]}{r.stderr[-1500:]}")
    jpath = board + '.drc.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'check_drc.py'), board,
                        '--quiet', '--clearance-margin', '0.1', '--json', jpath], capture_output=True, text=True,
                       env=env)
    try:
        drc = int(json.load(open(jpath))['violations'])
    except (OSError, ValueError, KeyError) as e:
        raise AssertionError(f"BROKEN TEST: check_drc failed on {board} ({e}):\n{r.stdout[-1500:]}{r.stderr[-1500:]}")
    return json.loads(line[len('ISSUES: '):]), drc


def copper(board, nets=None):
    """(tracks, vias, locked items) of BOARD's copper, on NETS when given: tracks and vias as multisets in nm"""
    from collections import Counter
    from kicad_parser import parse_kicad_pcb, mm_to_iu as nm
    p = parse_kicad_pcb(board)
    name = {i: n.name for i, n in p.nets.items()}
    keep = (lambda i: name.get(i) in nets) if nets else (lambda i: True)
    segs = Counter()
    locked = 0
    for s in p.segments:
        if getattr(s, 'graphic', False) or not keep(s.net_id):
            continue
        a, b = (nm(s.start_x), nm(s.start_y)), (nm(s.end_x), nm(s.end_y))
        segs[(min(a, b), max(a, b), nm(s.width), s.layer, name.get(s.net_id))] += 1
        locked += bool(getattr(s, 'locked', False))
    vias = Counter()
    for v in p.vias:
        if keep(v.net_id):
            vias[(nm(v.x), nm(v.y), nm(v.size), nm(v.drill), name.get(v.net_id))] += 1
            locked += bool(getattr(v, 'locked', False))
    return segs, vias, locked


#: a REAL KiCad behind the board (the api-server lane), not the fake
REAL = bool(os.environ.get('KRT_IPC_API_SERVER'))


def protected(board):
    """the nets BOARD's records protect (#521): the bus step's routed nets"""
    import tool_records
    from protected_nets import PRO_KEY
    return set((tool_records.effective_namespace(board) or {}).get(PRO_KEY) or {})


def fresh_live(src, live, unsaved=False):
    """The open board: a fresh fake-IPC board over a fresh copy of SRC (and its siblings) at LIVE, so the plugin's
    commits and project writes never touch SRC -- what a fresh pcbnew.LoadBoard gave the SWIG gate. UNSAVED: the
    document is LIVE and the commits go to a copy (fake_ipc_board.UNSAVED_ENV), as in a KiCad whose user has not
    saved. Returns the board, with a spy recording the KiCad lock of every track and via a commit adds."""
    from copy_board import copy_board
    import fake_ipc_board as fib
    from kicad_parser import kipy_locked
    d = os.path.dirname(live)
    if os.path.isdir(d):
        shutil.rmtree(d)
    os.makedirs(d)
    copy_board(src, live)
    if unsaved:
        os.environ[fib.UNSAVED_ENV] = '1'
    try:
        board = fib.install(live)
    finally:
        os.environ.pop(fib.UNSAVED_ENV, None)
    if REAL:
        return board                                # (it writes the locks into the file it saves)
    board.added_locks = [0, 0]                      # [locked, tracks and vias] over every commit
    real_push = board.push_commit

    def push(handle, message=''):
        for it in board._added:
            if type(it).__name__ in ('Track', 'ArcTrack', 'Via'):
                board.added_locks[0] += bool(kipy_locked(it))
                board.added_locks[1] += 1
        return real_push(handle, message)
    board.push_commit = push
    if not hasattr(board, 'get_groups'):
        # kipy's Board.get_groups (the #1279 sense-group read), which the fake does not serve: [] is the truth for
        # a board that draws no group, and a board that does is refused rather than read as groupless.
        with open(board.path, encoding='utf-8') as f:
            if '(group ' in f.read():
                raise AssertionError(f"BROKEN TEST: {board.path} has groups the fake board cannot serve")
        board.get_groups = lambda *a, **k: []
    return board


def main():
    try:
        import wx  # noqa: F401
        import kipy  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    import wx
    sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests', 'gui_parity')]
    run_arms = arms()
    py = step_python()
    if py is None:
        print("SKIP: no python here runs the bus step (route_bus.py must parse under it, and OR-Tools and the "
              "Rust router load); pass --python PY or set KRT_BUS_PYTHON. Under IPC the plugin's own python "
              "cannot hold OR-Tools (its protobuf clashes with kicad-python's), so this is a separate python")
        return 77
    print(f"the step's python: {py}", flush=True)
    print(f"arms: {', '.join(a for a in ALL_ARMS if a in run_arms)} (and layout, python, install)", flush=True)
    keep = _arg('--keep')
    tmp = keep or tempfile.mkdtemp(prefix='krt_bus_gate_')
    os.makedirs(os.path.join(tmp, 'in'), exist_ok=True)
    src = os.path.join(tmp, 'in', 'board.kicad_pcb')
    r = subprocess.run([py, os.path.join(REPO, 'awx', 'synth_bus.py'), src, '--pattern', 'sorted', '--k', '12',
                        '--cols', '7', '--depth', '4', '--copper', '4'], capture_output=True, text=True)
    if r.returncode or not os.path.isfile(src):
        raise AssertionError(f"BROKEN TEST: synth_bus.py failed: {r.stdout[-800:]}{r.stderr[-800:]}")

    # ---- the CLI, on the same file the dialog opens, from a terminal's environment
    cli_argv = [py, '-u', '-X', 'utf8', SCRIPT, src, os.path.join(tmp, 'cli', 'bus.kicad_pcb')] + SIZES
    cli_out = cli_argv[6]
    cli_secs = 0.0
    if run_arms & {'run', 'plan'}:
        print("CLI: route_bus.py", flush=True)
        cli_dir = os.path.dirname(cli_out)
        os.makedirs(cli_dir, exist_ok=True)
        env = {k: v for k, v in os.environ.items()
               if k not in ('PYTHONHOME', 'PYTHONPATH', 'BUS_EVENTS', 'REDO_MANIFEST', *FAKE_IPC_ENV)}
        t0 = time.time()
        r = subprocess.run(cli_argv, capture_output=True, text=True, timeout=RUN_TIMEOUT, cwd=cli_dir, env=env)
        cli_secs = time.time() - t0
        open(os.path.join(cli_dir, 'run.log'), 'w').write(r.stdout + r.stderr)
        if r.returncode != 0 or not os.path.isfile(cli_out):
            raise AssertionError(f"BROKEN TEST: the CLI run failed (rc={r.returncode}):\n{r.stdout[-2000:]}")
        cli_sum = summary_grade(cli_out)
        print(f"  CLI: {cli_secs:.0f} s, status {cli_sum[0]}, buses {cli_sum[1]}, group {cli_sum[2]}", flush=True)
        cli_g = grade(cli_out)
        bus_nets = protected(cli_out)

    # ---- the dialog, on the fake-IPC board, in an IPC plugin's environment
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    asked = []

    def _yes(msg='', *a, **k):
        asked.append(str(msg))
        return wx.YES
    wx.MessageBox = _yes
    os.environ.update(FAKE_IPC_ENV)
    live = os.path.join(tmp, 'live', 'board.kicad_pcb')
    board = fresh_live(src, live)
    from fake_ipc_board import build_pcb_data_like_ipc
    # routing_dialog.py is this branch's swig_gui.py (renamed by the IPC port).
    from kicad_routing_plugin.routing_dialog import RoutingDialog
    from kicad_routing_plugin.tab_names import MAIN_PAGES
    from kicad_routing_plugin import bus_gui
    from kicad_routing_plugin.autoroute_gui import python_for_subprocess
    from wx_pump import run_until
    dlg = RoutingDialog(None, build_pcb_data_like_ipc(live), live)
    try:
        print("layout", flush=True)
        pages = [dlg.notebook.GetPageText(i) for i in range(dlg.notebook.GetPageCount())]
        check("main pages, left to right, are MAIN_PAGES", tuple(pages) == MAIN_PAGES, pages)
        check("'Bus' right after 'Fanout'", pages.index('Bus') == pages.index('Fanout') + 1, pages)
        tab = dlg.bus_tab
        check("the Bus page is the Bus tab", dlg.notebook.GetPage(pages.index('Bus')) is tab)

        print("python", flush=True)
        own = python_for_subprocess()
        tab.options.bus_python.SetValue('')
        own_ok, own_what = tab.check_python(force=True)
        print(f"  the plugin's own python ({own}): {'ready' if own_ok else 'not ready'}: {own_what}", flush=True)
        check("the plugin's own python is probed with a reason when not ready",
              own_ok or ('does not parse' in own_what or 'ortools' in own_what.lower()), own_what)
        path_py = shutil.which('python3') or shutil.which('python')
        if not own_ok and path_py and os.path.realpath(path_py) == os.path.realpath(py):
            check("...and the ready python3 on PATH is offered (Use It)",
                  tab.suggested_python and os.path.realpath(tab.suggested_python) == os.path.realpath(py),
                  f"suggested {tab.suggested_python}; {tab.python_status.GetLabel()}")
        tab.options.bus_python.SetValue(py)
        ok, what = tab.check_python(force=True)
        check("the step's python is ready", ok, what)

        print("install", flush=True)
        pips, boxes = [], []
        real_pip, real_box = bus_gui._pip_install_threaded, wx.MessageBox
        bus_gui._pip_install_threaded = lambda pk, pr, python_exe: pips.append((pk, python_exe)) or (False, 'mocked')

        def _no(msg='', *a, **k):
            boxes.append(str(msg))
            return wx.NO
        wx.MessageBox = _no
        try:
            tab.options.bus_python.SetValue('')
            tab._on_install(None)
            refusal = boxes[-1] if boxes else ''
            check("Install OR-Tools refuses the plugin's own python, naming it and the protobuf clash",
                  len(boxes) == 1 and "cannot be installed into the plugin's own Python" in refusal
                  and own in refusal and 'protobuf' in refusal and 'kicad-python' in refusal, boxes)
            check("...and runs no pip", not pips, pips)
            boxes.clear()
            tab.options.bus_python.SetValue(py)
            tab._on_install(None)
            question = boxes[-1] if boxes else ''
            check("for a separate python it asks first, naming that python",
                  len(boxes) == 1 and question.startswith('Install ortools') and py in question
                  and "the plugin's own venv never loads it" in question, boxes)
            check("...and a No runs no pip", not pips, pips)
        finally:
            bus_gui._pip_install_threaded, wx.MessageBox = real_pip, real_box
            tab.options.bus_python.SetValue(py)

        # the shared sizes: the CLI's flags (Min Clearance as a ceiling, track, via, drill)
        def set_sizes():
            dlg.clearance.SetValue(0.1)
            dlg.clearance_check.SetValue(True)
            dlg.clearance_ceiling_check.SetValue(True)
            for name, v in (('track_width', 0.1), ('via_size', 0.35), ('via_drill', 0.15)):
                getattr(dlg, name).SetValue(v)
                getattr(dlg, name + '_check').SetValue(True)
        set_sizes()

        if 'find' in run_arms:
            print("find", flush=True)
            check("--find starts", tab.find(), tab.status_text.GetLabel())
            run_until(lambda: not tab.is_busy(), 300)
            rows = tab.buses.rows
            check("--find lists SD1 -> SU1, 12 nets, checked",
                  [(r_['spec'], r_['nets'], r_['checked']) for r_ in rows] == [('SD1:SU1', 12, True)],
                  f"{rows}; {tab.status_text.GetLabel()}")
            check("...the board's arrays", tab.buses.arrays == ['SD1', 'SU1'], tab.buses.arrays)
            check("...and the run names none (the step finds the same)", tab.buses.argv_buses() is None)

        def drive(stop_at=None):
            if not tab.run():
                raise AssertionError(f"BROKEN TEST: the tab did not start: {tab.status_text.GetLabel()}")
            if stop_at:
                run_until(lambda: any(e_ for e_ in [tab.model.latest] if e_ and e_.get('stage') == stop_at)
                          or not tab.is_busy(), RUN_TIMEOUT)
                tab._on_stop(None)
            if not run_until(lambda: not tab.is_busy(), RUN_TIMEOUT):
                tab._on_stop(None)
                run_until(lambda: not tab.is_busy(), 30)
                raise AssertionError("BROKEN TEST: the tab's run timed out")

        tail = lambda a: a[1:5] + a[7:]                                  # noqa: E731  (the python and the paths)
        gui_secs = 0.0
        if 'run' in run_arms:
            print("run", flush=True)
            # (a REDO_MANIFEST in KiCad's environment: the child records itself, as the CLI does)
            man = os.path.join(tmp, 'gui', 'redo_commands.sh')
            os.makedirs(os.path.dirname(man), exist_ok=True)
            os.environ.update(REDO_MANIFEST=man, REDO_RUNDIR=os.path.dirname(man))
            t0 = time.time()
            try:
                drive()
            finally:
                os.environ.pop('REDO_MANIFEST', None)
                os.environ.pop('REDO_RUNDIR', None)
            gui_secs = time.time() - t0
            check("the tab's command is the CLI's, argument for argument",
                  tail(tab.argv) == tail(cli_argv) and tab.argv[4] == SCRIPT, f"tab {tab.argv} cli {cli_argv}")
            check("the run exits 0 with its output", tab.returncode == 0 and os.path.isfile(tab.output),
                  tab.status_text.GetLabel())
            import shlex
            rec = [ln for ln in (open(man, encoding='utf-8').read().splitlines() if os.path.isfile(man) else [])
                   if ln and not ln.startswith('#') and ln != 'set -e']
            leaked = sorted({t.split('=', 1)[0] for ln in rec for t in shlex.split(ln)
                             if t.split('=', 1)[0] in FAKE_IPC_ENV})
            check("the GUI run is in the redo manifest: one line, the tab's command",
                  len(rec) == 1 and shlex.split(rec[0]) == ['python3'] + tab.argv[1:],
                  (f"the line carries KiCad's IPC session ({', '.join(leaked)}) as replay knobs; " if leaked
                   else '') + f"{rec}")
            evs = [json.loads(ln) for ln in open(tab.events_path, encoding='utf-8')]
            kinds = {(e['stage'], e['kind']) for e in evs}
            check("the events file names every stage", {('capture', 'end'), ('ends', 'end'), ('route', 'start'),
                                                        ('fanout', 'end'), ('solve', 'end'), ('loop', 'end'),
                                                        ('lay', 'end'), ('bus', 'graded'), ('step', 'end')}
                  <= kinds, sorted(kinds))
            m = tab.model
            check("the model read every event", m.events == len(evs), f"{m.events} of {len(evs)}")
            flat = m.flat()
            g = m.rows.get(('g', 'SD1'))
            b = m.rows.get(('b', 'SD1:SU1'))
            check("a group row and a bus row, both done", g and b and g['state'] == 'done' and b['state'] == 'done',
                  [(r_['label'], r_['state']) for r_ in flat])
            check("the bus's stages: capture, fanout, solve, loop, lay",
                  [r_['stage'] for r_ in flat if r_['parent'] == ('b', 'SD1:SU1')]
                  == ['capture', 'fanout', 'solve', 'loop', 'lay'],
                  [r_['stage'] for r_ in flat if r_['parent'] == ('b', 'SD1:SU1')])
            check("the bus row's result: lanes 12/12, open 0, DRC 0", b and b['result'].startswith('lanes 12/12; ')
                  and 'open 0, DRC 0' in b['result'], b and b['result'])
            check("the list shows every row", tab.progress_list.GetItemCount() == len(flat),
                  f"{tab.progress_list.GetItemCount()} of {len(flat)}")
            check("the gauges end full", tab.progress_bar.GetValue() == 100 and tab.bus_gauge.GetValue() == 100,
                  f"{tab.stage_count.GetLabel()}, {tab.bus_count.GetLabel()}")
            check("the status says it finished", tab.status_text.GetLabel().startswith('Finished in'),
                  tab.status_text.GetLabel())
            check("Apply is armed", tab.apply_btn.IsEnabled())
            gui_sum = summary_grade(tab.output)
            print(f"  tab: {gui_secs:.0f} s, status {gui_sum[0]}, buses {gui_sum[1]}, group {gui_sum[2]}",
                  flush=True)
            check("the step's own grade is the CLI run's (status, each bus's lanes/vias/copper/connected/drc, "
                  "the group's open/drc/walled)", gui_sum == cli_sum, f"tab {gui_sum} cli {cli_sum}")
            gui_g = grade(tab.output)
            print(f"  check_connected / check_drc: CLI {len(cli_g[0])} issue(s), {cli_g[1]} DRC; "
                  f"tab {len(gui_g[0])} issue(s), {gui_g[1]} DRC", flush=True)
            check("check_connected and check_drc: the same on both outputs", cli_g == gui_g,
                  f"cli {cli_g} gui {gui_g}")
            cs, cv, cl = copper(cli_out, bus_nets)
            gs, gv, gl = copper(tab.output, protected(tab.output))
            print(f"  bus copper: CLI {sum(cs.values())} tracks, {sum(cv.values())} vias, {cl} locked; "
                  f"tab {sum(gs.values())} tracks, {sum(gv.values())} vias, {gl} locked", flush=True)
            check("the same bus nets protected on both outputs", bus_nets and protected(tab.output) == bus_nets,
                  f"cli {sorted(bus_nets)} tab {sorted(protected(tab.output))}")
            check("the same bus copper, to the nm (tracks, vias, locks)", (cs, cv, cl) == (gs, gv, gl),
                  f"tracks {sum(cs.values())}/{sum(gs.values())} vias {sum(cv.values())}/{sum(gv.values())}")
            out_locked = copper(tab.output)[2] - copper(src)[2]       # the locks the output's new copper carries

        if 'apply' in run_arms:
            print("apply", flush=True)
            check("Apply applies", tab.apply(confirm=True), tab.status_text.GetLabel())
            check("...after asking, with the list of changes",
                  any("The open board is made to match the step's output" in a_ for a_ in asked), asked[-1:])
            saved = os.path.join(tmp, 'gui', 'applied.kicad_pcb')
            os.makedirs(os.path.dirname(saved), exist_ok=True)
            board.save_as(saved, overwrite=True, include_project=True)          # kipy's save
            sg = grade(saved)
            check("the live board, saved, grades as the CLI's output", sg == cli_g, f"saved {sg} cli {cli_g}")
            ss, sv, sl = copper(saved, bus_nets)
            check("...its bus copper the tab's output's", (ss, sv) == (gs, gv),
                  f"tracks {sum(ss.values())}/{sum(gs.values())} vias {sum(sv.values())}/{sum(gv.values())}")
            asked, new = (sl, 'the saved file') if REAL else board.added_locks
            print(f"  locks: the Apply committed {asked} of {new} new tracks/vias locked; the output's new copper "
                  f"has {out_locked} (the saved file {sl}: the fake writes none)", flush=True)
            check("...the lanes locked: every lock the output carries is asked of KiCad",
                  out_locked > 0 and asked == out_locked, f"{asked} locked, output {out_locked}")
            got = protected(board.path if REAL else saved)
            check("...the bus nets protected in its records", got == bus_nets, f"{sorted(got)}")

        if 'plan' in run_arms:
            print("plan", flush=True)
            board2 = fresh_live(src, live)
            dlg._sync_pcb_data_from_board()
            from kicad_routing_plugin.ai_plan import PlanExecutor, parse_plan_result, step_label
            steps, errs = parse_plan_result(json.dumps({'steps': [{'action': 'bus', 'params': {
                'clearance_ceiling': 0.1, 'track_width': 0.1, 'via_size': 0.35, 'via_drill': 0.15}}]}))
            check("the plan parses: one bus step", steps and [s['action'] for s in steps] == ['bus'], errs)
            check("its label", steps and step_label(1, steps[0]) == '1. Bus step: the buses it finds (--find)',
                  steps and step_label(1, steps[0]))
            status, done = {}, {}
            ex = PlanExecutor(dlg, steps, [0], on_status=lambda i, s: status.__setitem__(i, s),
                              on_finished=lambda n, why: done.update(n=n, why=why), log=lambda m_: None, quiet=True)
            ex.start()
            if not run_until(lambda: 'n' in done, RUN_TIMEOUT):
                raise AssertionError("BROKEN TEST: the plan did not finish")
            check("the plan's bus step is done", status.get(0) == 'done' and done.get('why') is None,
                  f"{status} {done}; {tab.status_text.GetLabel()}")
            check("...it ran the CLI's command", tail(tab.argv) == tail(cli_argv), f"{tab.argv}")
            plan_saved = os.path.join(tmp, 'plan', 'applied.kicad_pcb')
            os.makedirs(os.path.dirname(plan_saved), exist_ok=True)
            board2.save_as(plan_saved, overwrite=True, include_project=True)
            pg = grade(plan_saved)
            check("...and the live board after it grades as the CLI's output", pg == cli_g,
                  f"plan {pg} cli {cli_g}")
            got = protected(board2.path if REAL else plan_saved)
            check("...its bus nets protected", got == bus_nets, f"{sorted(got)}")

        if 'stop' in run_arms:
            print("stop", flush=True)
            drive(stop_at='capture')
            check("Stop ends the run and says so", tab.status_text.GetLabel().startswith('Stopped after'),
                  tab.status_text.GetLabel())
            check("...no Apply", not tab.apply_btn.IsEnabled())
            check("...no row left running", not any(r_['state'] == 'running' for r_ in tab.model.flat()),
                  [(r_['label'], r_['state']) for r_ in tab.model.flat()])
            check("...the step's process group is gone", tab._child is None)

        if 'snapshot' in run_arms:
            print("snapshot", flush=True)
            # The open document is LIVE, unsaved: the user's edit (one via) is on the board KiCad holds, not in
            # the file. The step must see it, as main's pcbnew.GetBoard() snapshot did.
            from kicad_parser import parse_kicad_pcb
            from kicad_ipc_adapter import begin_commit, make_via
            board3 = fresh_live(src, live, unsaved=True)
            lo_x, lo_y, _hx, _hy = parse_kicad_pcb(live).board_info.board_bounds
            with begin_commit(board3, "the user's unsaved edit") as c:
                c.add(make_via(c.net_map, lo_x + 1.0, lo_y + 1.0, MARK_SIZE, MARK_DRILL))

            def marks(path):
                return sum(1 for v in parse_kicad_pcb(path).vias
                           if abs(v.size - MARK_SIZE) < 1e-6 and abs(v.drill - MARK_DRILL) < 1e-6)
            now = board3.path
            if REAL:                                # (nothing but KiCad holds it: a copy to read)
                now = os.path.join(tmp, 'unsaved', 'board.kicad_pcb')
                os.makedirs(os.path.dirname(now), exist_ok=True)
                board3.save_as(now, overwrite=True, include_project=False)
            if marks(now) != 1 or marks(live) != 0:
                raise AssertionError(f"BROKEN TEST: the unsaved edit is not live-only (live board "
                                     f"{marks(now)}, the document's file {marks(live)})")
            dlg._sync_pcb_data_from_board()
            check("--find starts on the unsaved board", tab.find(), tab.status_text.GetLabel())
            run_until(lambda: not tab.is_busy(), 300)
            staged = os.path.join(tab.find_dir or '', 'input.kicad_pcb')
            check("the step's snapshot is the LIVE board: the unsaved edit is in it",
                  os.path.isfile(staged) and marks(staged) == 1,
                  f"{staged}: {marks(staged) if os.path.isfile(staged) else 'missing'} marker via(s)")
            check("...and the document's file is untouched", marks(live) == 0, f"{marks(live)} marker via(s)")
    finally:
        try:
            dlg.Destroy()
        except Exception:                                         # noqa: BLE001
            pass
    print(f"\nwork folder: {tmp}")
    if FAILS:
        print(f"VERDICT: FAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    if run_arms != set(ALL_ARMS):
        print(f"VERDICT: PARTIAL (--arms {','.join(a for a in ALL_ARMS if a in run_arms)}): those arms pass")
        return 0
    print(f"VERDICT: the Bus tab runs the CLI's command and its result grades as the CLI's "
          f"(CLI {cli_secs:.0f} s, tab {gui_secs:.0f} s)")
    return 0


if __name__ == '__main__':
    sys.exit(main())
