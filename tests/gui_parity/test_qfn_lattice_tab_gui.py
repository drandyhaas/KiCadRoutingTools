#!/usr/bin/env python3
"""The Fanout tab's QFN lattice option (experimental, kicad_routing_plugin/fanout_gui.py) against
awx/qfn_lattice.py run by the CLI.

With "Lattice fanout (experimental)" ticked on the QFN panel, Fanout runs the lattice for the selected part as a CHILD
PROCESS on a snapshot of the open board (qfn_lattice_run.build_argv: the CLI's own command line), and applies its
output to the live board (result_apply, as the Bus tab applies its step's). This gate drives the REAL tab on a REAL
headless RoutingDialog (nothing mocked but the message boxes) on a generated QFN bench -- a 32-pin QFN whose nets go
to one connector (tests/stress/qfn_synth/synth_qfn.py), two copper layers, about 10 s a lattice run -- laid at sizes
too large for its pins (0.3 mm clearance and track) so the lattice's escalation runs and declares its net class:

  layout   the QFN panel shows the option OFF, its escalation item 0 the lattice's own 'off', no partners, no cap room,
           and its controls greyed while it is off
  python   the lattice runs under the Bus tab's Python when it is set, else KiCad's own, probed in a child (its
           modules need numpy, shapely and the Rust router): KiCad's is reported with the reason it is
           not ready, where it is not
  off      with the option off, Fanout runs the stub fanout (qfn_fanout's engine) and never the lattice
  run      on, the tab's command is the CLI's, argument for argument (but the python and the work-folder paths); with
           REDO_MANIFEST in KiCad's environment the child records that command, as the CLI does; it exits 0
  progress while it runs, the child's KRT_PROGRESS lines (the tab sets KICAD_PROGRESS_LINES: child_run.progress_env)
           move the tab's status line -- the round, the part, the lattice's start and lanes -- and its bar, rising;
           none of them lands in the Log
  apply    the live board, saved, carries the CLI output's copper exactly (tracks and vias to the nm, each via's
           protection spec), the net class the escalation declared (lattice_rung: its sizes, every net of it) -- in
           the project and in the dialog's own net classes after the apply's re-sync --, and Board Setup minimums no
           higher than the CLI's project
  plan     a one-step AI plan -- {"action": "fanout", "kind": "qfn", "params": {"qfn_lattice": true, ...}} -- run by the
           real PlanExecutor: the same command, the step done, the same board
  reset    reset_params_to_defaults turns the option off and its options back to the CLI's omitted flags

ipc-migration: the dialog is routing_dialog.RoutingDialog (main's swig_gui), and its live board is
tests/gui_parity/fake_ipc_board installed on a copy of the bench (kicad_ipc_adapter's board is that file, every commit
flushed back to it), where main loaded the bench with pcbnew and set pcbnew.GetBoard. So:
  * "the live board, saved" is the fake board's save_as (the board file with its .kicad_pro), where main called
    pcbnew.SaveBoard;
  * the apply goes through result_apply's kipy twin (plan_apply(..., declare_classes=True) / run_apply): the declared
    lattice_rung class and its patterns are written into the open board's .kicad_pro, not into a live NETCLASS. Main's
    "live" check read pcbnew's effective net class of each net; its IPC twin here is the dialog's own net classes
    (PCBData.net_to_class / netclass_params), which the apply's re-sync (_sync_pcb_data_from_board) re-reads from that
    project -- what the dialog's next step routes the nets at;
  * the plan arm re-opens the pristine bench at the live board's path (main: pcbnew.LoadBoard of the bench), so the
    dialog's board file and the adapter's board stay one file;
  * the bench is still saved once by pcbnew, as on main: not to read it (both fronts here read the text file) but
    to have it in the format KiCad itself writes -- what a live KiCad's board is -- since only a board of that format
    can declare a via's Type VII stamps, which the apply arm grades (the synth's own file cannot: the CLI then stamps
    no via and the gate stops BROKEN). pcbnew is the bench's writer here and nothing else.

Needs a python with wx + kipy for the dialog (KiCad's, with kicad-python) and pcbnew for the bench, and a python the
lattice runs under (--python, else $KRT_BUS_PYTHON, else this one, else the first python3 on PATH that loads it).
Re-execs into one with wx + kipy (headless_plan.reexec_into_kicad); exits 77 with a SKIP: reason when any is missing
-- never 0.

    python3 tests/gui_parity/test_qfn_lattice_tab_gui.py [--keep DIR] [--python PY]
"""
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import time

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCRIPT = os.path.join(REPO, 'awx', 'qfn_lattice.py')
SYNTH = os.path.join(REPO, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py')
PART, PARTNER = 'U1', 'J1'
# sizes too large for the part's 0.5 mm pins: the lattice escalates (fab) and declares its class
OPTS = ['--clearance', '0.3', '--track-width', '0.3', '--escalation', 'fab', '--cap-room']
RUN_TIMEOUT = 900
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def _arg(flag):
    return sys.argv[sys.argv.index(flag) + 1] if flag in sys.argv else None


def lattice_python():
    """A python the lattice runs under (qfn_lattice_run.PROBE passes), or None: --python, else $KRT_BUS_PYTHON (the
    awx steps' python, as the bus gate takes it), else KiCad's own, else the first python3 on PATH."""
    sys.path.insert(0, REPO)
    from kicad_routing_plugin import bus_progress as bp
    from kicad_routing_plugin import qfn_lattice_run as ql
    for c in (_arg('--python'), os.environ.get('KRT_BUS_PYTHON'), sys.executable, shutil.which('python3'),
              shutil.which('python')):
        if not c or not os.path.exists(c):
            continue
        r = subprocess.run(ql.probe_argv(c), capture_output=True, text=True, timeout=180,
                           env={k: v for k, v in os.environ.items() if k not in ('PYTHONHOME', 'PYTHONPATH')})
        if bp.probe_verdict(r.returncode, r.stdout + r.stderr)['ok']:
            return c
    return None


def shape(argv):
    """ARGV without the python and the paths: the script's name, then every argument but the two boards and
    --json-out's file."""
    out, skip = [os.path.basename(argv[4])], False
    for a in argv[7:]:
        if skip:
            out.append('<json>')
            skip = False
            continue
        out.append(a)
        skip = a == '--json-out'
    return argv[1:4] + out


def copper(board):
    """(tracks, vias) of BOARD as multisets in nm, a via with its protection spec"""
    from collections import Counter
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb, mm_to_iu as nm
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(board)
    name = {i: n.name for i, n in p.nets.items()}
    segs = Counter()
    for s in p.segments:
        if getattr(s, 'graphic', False):
            continue
        a, b = (nm(s.start_x), nm(s.start_y)), (nm(s.end_x), nm(s.end_y))
        segs[(min(a, b), max(a, b), nm(s.width), s.layer, name.get(s.net_id))] += 1
    vias = Counter()
    for v in p.vias:
        vias[(nm(v.x), nm(v.y), nm(v.size), nm(v.drill), tuple(v.layers or ()), name.get(v.net_id),
              tuple(sorted((getattr(v, 'tenting_attrs', None) or {}).items())))] += 1
    return segs, vias


def project(board):
    with open(board[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as fh:
        return json.load(fh)


def rung_class(pro):
    """(lattice_rung's sizes, its patterns) in a project, or (None, set())"""
    ns = pro.get('net_settings') or {}
    cls = next((c for c in ns.get('classes') or [] if c.get('name') == 'lattice_rung'), None)
    sizes = {k: cls.get(k) for k in ('clearance', 'track_width', 'via_diameter', 'via_drill')} if cls else None
    return sizes, {p['pattern'] for p in ns.get('netclass_patterns') or [] if p.get('netclass') == 'lattice_rung'}


def rules(pro):
    return ((pro.get('board') or {}).get('design_settings') or {}).get('rules') or {}


def reopen(src, live):
    """The bench opened afresh at LIVE: its board file and project siblings copied over whatever LIVE's are (a
    sibling the bench has not is removed), as a KiCad that re-opens the pristine bench there would hold it."""
    from copy_board import SIBLING_EXTS
    shutil.copyfile(src, live)
    for ext in SIBLING_EXTS:
        a, b = src[:-len('.kicad_pcb')] + ext, live[:-len('.kicad_pcb')] + ext
        if os.path.isfile(a):
            shutil.copyfile(a, b)
        elif os.path.isfile(b):
            os.remove(b)


def main():
    sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests', 'gui_parity')]
    import headless_plan
    if not headless_plan.have_kicad_python():
        headless_plan.reexec_into_kicad(__file__)
        print(f"SKIP: needs a python with wx + kipy ({headless_plan.PLUGIN_IMPORTS}) for the dialog; none found")
        return 77
    import wx
    try:
        import pcbnew                               # (the bench's writer only; see the docstring)
    except ImportError as e:
        print(f"SKIP: pcbnew writes the bench in KiCad's own format, and this python has none ({e})")
        return 77
    py = lattice_python()
    if py is None:
        print("SKIP: no python here runs the lattice (its modules must load under it: numpy, shapely, "
              "the Rust router); pass --python PY or set KRT_BUS_PYTHON")
        return 77
    print(f"the lattice's python: {py}", flush=True)
    keep = _arg('--keep')
    # (no name of the tab's own work folders, which it clears away)
    tmp = keep or tempfile.mkdtemp(prefix='krt_gate_qfn_lattice_')
    for d in ('in', 'cli', 'gui', 'plan', 'live'):
        os.makedirs(os.path.join(tmp, d), exist_ok=True)

    # ---- the bench, saved once by pcbnew: the file the dialog opens (a copy of it) and the CLI reads
    raw = os.path.join(tmp, 'in', 'raw.kicad_pcb')
    r = subprocess.run([py, SYNTH, raw, '--family', 'q32p5', '--order', 'conn:1', '--seed', '0'],
                       capture_output=True, text=True)
    if r.returncode or not os.path.isfile(raw):
        raise AssertionError(f"BROKEN TEST: synth_qfn.py failed: {r.stdout[-800:]}{r.stderr[-800:]}")
    src = os.path.join(tmp, 'in', 'board.kicad_pcb')
    pcbnew.SaveBoard(src, pcbnew.LoadBoard(raw))
    if not (os.path.isfile(src) and os.path.isfile(src[:-len('.kicad_pcb')] + '.kicad_pro')):
        raise AssertionError("BROKEN TEST: the bench was not saved with its project")

    # ---- the CLI, from a terminal's environment
    print("CLI: qfn_lattice.py", flush=True)
    cli_out = os.path.join(tmp, 'cli', 'lattice.kicad_pcb')
    cli_argv = [py, '-u', '-X', 'utf8', SCRIPT, src, cli_out, '--component', PART, '--component',
                PARTNER] + OPTS + ['--json-out', os.path.join(tmp, 'cli', 'lattice.json')]
    env = {k: v for k, v in os.environ.items()
           if k not in ('REDO_MANIFEST', 'REDO_RUNDIR', 'PYTHONHOME', 'PYTHONPATH')}
    t0 = time.time()
    r = subprocess.run(cli_argv, capture_output=True, text=True, timeout=RUN_TIMEOUT, cwd=os.path.join(tmp, 'cli'),
                       env=env)
    cli_secs = time.time() - t0
    open(os.path.join(tmp, 'cli', 'run.log'), 'w').write(r.stdout + r.stderr)
    if r.returncode != 0 or not os.path.isfile(cli_out):
        raise AssertionError(f"BROKEN TEST: the CLI run failed (rc={r.returncode}):\n{r.stdout[-2000:]}{r.stderr[-2000:]}")
    cli_cu = copper(cli_out)
    cli_pro = project(cli_out)
    cli_cls = rung_class(cli_pro)
    print(f"  CLI: {cli_secs:.0f} s, {sum(cli_cu[0].values())} tracks, {sum(cli_cu[1].values())} vias, "
          f"lattice_rung {cli_cls[0]} on {len(cli_cls[1])} net(s)", flush=True)
    if not (cli_cls[0] and cli_cls[1] and sum(cli_cu[1].values())):
        raise AssertionError("BROKEN TEST: the CLI run declared no lattice_rung class or laid no via -- the bench no "
                             "longer escalates at these sizes, so the apply of a declared class goes untested")
    if not any(k[-1] for k in cli_cu[1]):
        raise AssertionError("BROKEN TEST: no via of the CLI's output carries a protection spec (a via in solder "
                             "declared Type VII), so the apply of the stamps goes untested")

    # ---- the dialog
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    wx.MessageBox = lambda *a, **k: wx.OK
    # the open board: the bench at its own path, the fake IPC board's file (kicad_ipc_adapter's board)
    import kicad_parser
    from fake_ipc_board import install
    live = os.path.join(tmp, 'live', 'board.kicad_pcb')
    reopen(src, live)
    board = install(live)
    from kicad_routing_plugin.routing_dialog import RoutingDialog
    from kicad_routing_plugin.ai_plan import _select_component
    from wx_pump import run_until
    dlg = RoutingDialog(None, kicad_parser.build_pcb_data_from_board(board), live)
    try:
        tab = dlg.fanout_tab
        qo = tab.qfn_options

        print("layout", flush=True)
        check("the option is there, OFF", hasattr(qo, 'qfn_lattice') and not qo.qfn_lattice.GetValue())
        check("its escalation is the lattice's own 'off'", qo.lattice_escalation.GetStringSelection() == 'off',
              qo.lattice_escalation.GetStringSelection())
        check("no partners, no cap room", qo.lattice_partners.GetValue() == '' and not qo.lattice_cap_room.GetValue())
        check("its controls greyed while it is off",
              not (qo.lattice_partners.IsEnabled() or qo.lattice_escalation.IsEnabled()
                   or qo.lattice_cap_room.IsEnabled()) and qo.extension.IsEnabled())

        print("python", flush=True)
        dlg.bus_tab.options.bus_python.SetValue('')
        own, own_ok, own_what = tab.lattice_python(force=True)
        print(f"  KiCad's own python: {own_what}", flush=True)
        check("KiCad's own python is probed, with the reason when it is not ready",
              own_ok or ('does not parse' in own_what or 'does not load' in own_what), own_what)
        dlg.bus_tab.options.bus_python.SetValue(py)
        got, ok_, what = tab.lattice_python(force=True)
        check("the Bus tab's Python is the lattice's, and it is ready", got == py and ok_, what)

        tab.fanout_type.SetSelection(1)
        tab._on_type_changed(None)
        check("the part is in the tab's dropdown", _select_component(tab.net_panel, PART))
        fp = dlg.pcb_data.footprints[PART]
        tab.net_panel.set_selected_nets(sorted({p.net_name for p in fp.pads if p.net_id and p.net_name}))

        print("off", flush=True)
        import qfn_fanout
        real_engine, real_apply, real_lattice = (qfn_fanout.generate_qfn_fanout, tab._apply_fanout_results,
                                                 tab._run_qfn_lattice)
        seen = {'engine': 0, 'lattice': 0}

        def _engine(*a, **k):
            seen['engine'] += 1
            return real_engine(*a, **k)

        def _lattice(*a, **k):
            seen['lattice'] += 1
            return real_lattice(*a, **k)
        try:
            qfn_fanout.generate_qfn_fanout = _engine
            tab._apply_fanout_results = lambda *a, **k: None       # (the stub fanout is not this gate's)
            tab._run_qfn_lattice = _lattice
            tab._on_fanout(None)
            run_until(lambda: not tab._running, 300)
        finally:
            qfn_fanout.generate_qfn_fanout = real_engine
            tab._apply_fanout_results = real_apply
            tab._run_qfn_lattice = real_lattice
        check("off: Fanout runs the stub fanout's engine", seen['engine'] == 1, seen)
        check("off: ...and never the lattice", seen['lattice'] == 0 and tab.lattice_argv is None, seen)

        # the shared sizes: the CLI's --clearance and --track-width; the lattice's own options
        for name, v in (('clearance', 0.3), ('track_width', 0.3)):
            getattr(dlg, name).SetValue(v)
            getattr(dlg, name + '_check').SetValue(True)
        dlg.clearance_ceiling_check.SetValue(False)
        qo.qfn_lattice.SetValue(True)
        qo.lattice_partners.SetValue(PARTNER)
        qo.lattice_escalation.SetStringSelection('fab')
        qo.lattice_cap_room.SetValue(True)
        qo.sync_lattice_enables()
        check("on: its controls enabled, the stub fanout's greyed",
              qo.lattice_partners.IsEnabled() and qo.lattice_escalation.IsEnabled() and not qo.extension.IsEnabled())

        def drive():
            tab._on_fanout(None)
            if not run_until(lambda: not tab._running, RUN_TIMEOUT):
                tab._cancel_requested = True
                run_until(lambda: not tab._running, 30)
                raise AssertionError("BROKEN TEST: the tab's lattice run timed out")

        print("run", flush=True)
        man = os.path.join(tmp, 'gui', 'redo_commands.sh')
        os.environ.update(REDO_MANIFEST=man, REDO_RUNDIR=os.path.dirname(man))
        t0 = time.time()
        shown = []                                  # ('label'|'value', what) the tab showed while the child ran
        _lbl, _val = tab.status_text.SetLabel, tab.progress_bar.SetValue
        tab.status_text.SetLabel = lambda s_, _f=_lbl: (shown.append(('label', str(s_))), _f(s_))[1]
        tab.progress_bar.SetValue = lambda v_, _f=_val: (shown.append(('value', int(v_))), _f(v_))[1]
        try:
            drive()
        finally:
            os.environ.pop('REDO_MANIFEST', None)
            os.environ.pop('REDO_RUNDIR', None)
            tab.status_text.SetLabel, tab.progress_bar.SetValue = _lbl, _val
        gui_secs = time.time() - t0
        argv = tab.lattice_argv or []
        check("the tab's command is the CLI's, argument for argument",
              len(argv) > 7 and shape(argv) == shape(cli_argv) and argv[4] == SCRIPT,
              f"tab {argv} cli {cli_argv}")
        check("...on a snapshot in its own work folder, never the open board's file",
              len(argv) > 7 and os.path.dirname(argv[5]) == tab.lattice_workdir and argv[5] not in (src, live),
              argv[5:7])
        check("the run exits 0 with its output", tab.lattice_returncode == 0 and os.path.isfile(tab.lattice_output or ''),
              tab.status_text.GetLabel())
        rec = [ln for ln in (open(man, encoding='utf-8').read().splitlines() if os.path.isfile(man) else [])
               if ln and not ln.startswith('#') and ln != 'set -e']
        check("the GUI run is in the redo manifest: one line, the tab's command",
              len(rec) == 1 and shlex.split(rec[0]) == ['python3'] + argv[1:], rec)
        check("the tab's output carries the CLI's copper", copper(tab.lattice_output) == cli_cu)
        check("...and the CLI's lattice_rung", rung_class(project(tab.lattice_output)) == cli_cls,
              f"{rung_class(project(tab.lattice_output))} vs {cli_cls}")

        print("progress", flush=True)
        lat = [w for k, w in shown if k == 'label' and w.startswith('QFN lattice: ')]
        check("the child's progress lines move the status line", len(set(lat)) >= 5, len(set(lat)))
        check("...naming the round, the part and the lattice's start",
              # (whichever part and start the line stood at when it was read: a quick run is past the first by then)
              any(re.search(rf'round 1/\d+, ({PART}|{PARTNER}): lattice start [1-5]/5', w) for w in lat), sorted(set(lat)))
        vals = [w for k, w in shown if k == 'value' and 0 < w < 100]
        check("...and the bar, rising", len(set(vals)) >= 3 and all(b >= a for a, b in zip(vals, vals[1:])), vals[:30])
        check("no progress line lands in the Log", not any(ln.lstrip().startswith('KRT_PROGRESS')
                                                           for ln in tab._lattice_lines))

        print("apply", flush=True)
        stats = tab.last_lattice_apply or {}
        check("the tab applied its output", bool(stats.get('copper')), tab.status_text.GetLabel())
        check("...removing nothing", (stats.get('copper') or {}).get('removed') == 0, stats.get('copper'))
        saved = os.path.join(tmp, 'gui', 'applied.kicad_pcb')
        board.save_as(saved)                        # the board file with its project (kipy's save_as)
        s_cu = copper(saved)
        check("the live board, saved, carries the CLI output's copper (tracks, vias, each via's protection)",
              s_cu == cli_cu, f"tracks {sum(s_cu[0].values())}/{sum(cli_cu[0].values())} vias "
              f"{sum(s_cu[1].values())}/{sum(cli_cu[1].values())}; only live {list((s_cu[0] - cli_cu[0]))[:3]} "
              f"only CLI {list((cli_cu[0] - s_cu[0]))[:3]}")
        s_pro = project(saved)
        check("...the net class the escalation declared, its sizes and every net of it",
              rung_class(s_pro) == cli_cls, f"{rung_class(s_pro)} vs {cli_cls}")
        # (IPC: no live NETCLASS -- the dialog's own classes, re-read from the project by the apply's re-sync)
        pd = dlg.pcb_data
        eff = {((pd.netclass_params or {}).get((pd.net_to_class or {}).get(n)) or {}).get('clearance')
               for n in sorted(cli_cls[1])[:5]}
        check("...the dialog's net classes after the apply: its nets take the class's clearance",
              eff == {cli_cls[0]['clearance']}, eff)
        high = {k: (rules(s_pro).get(k), v) for k, v in rules(cli_pro).items()
                if k.startswith('min_') and isinstance(v, (int, float))
                and isinstance(rules(s_pro).get(k), (int, float)) and rules(s_pro)[k] > v + 1e-6}
        check("...Board Setup minimums no higher than the CLI's project", not high, high)

        print("plan", flush=True)
        reopen(src, live)                           # the bench re-opened at the open board's path
        board2 = install(live)
        dlg._sync_pcb_data_from_board()
        from kicad_routing_plugin.ai_plan import PlanExecutor, parse_plan_result, step_label
        steps, errs = parse_plan_result(json.dumps({'steps': [{
            'action': 'fanout', 'kind': 'qfn', 'component': PART, 'nets': ['*'],
            'params': {'qfn_lattice': True, 'lattice_partners': [PARTNER], 'lattice_escalation': 'fab',
                       'lattice_cap_room': True, 'clearance': 0.3, 'track_width': 0.3}}]}))
        check("the plan parses: one fanout step", steps and [s['action'] for s in steps] == ['fanout'], errs)
        check("its label", steps and step_label(1, steps[0]) == f'1. Fanout {PART} (QFN lattice)',
              steps and step_label(1, steps[0]))
        dlg.reset_params_to_defaults()
        tab.lattice_argv = None
        status, done = {}, {}
        ex = PlanExecutor(dlg, steps, [0], on_status=lambda i, s: status.__setitem__(i, s),
                          on_finished=lambda n, why: done.update(n=n, why=why), log=lambda m_: None, quiet=True)
        ex.start()
        if not run_until(lambda: 'n' in done, RUN_TIMEOUT):
            raise AssertionError("BROKEN TEST: the plan did not finish")
        check("the plan's fanout step is done", status.get(0) == 'done' and done.get('why') is None,
              f"{status} {done}; {tab.status_text.GetLabel()}")
        check("...it ran the CLI's command", tab.lattice_argv and shape(tab.lattice_argv) == shape(cli_argv),
              f"{tab.lattice_argv}")
        plan_saved = os.path.join(tmp, 'plan', 'applied.kicad_pcb')
        board2.save_as(plan_saved)
        check("...and the live board after it carries the CLI output's copper and class",
              copper(plan_saved) == cli_cu and rung_class(project(plan_saved)) == cli_cls)

        print("reset", flush=True)
        dlg.reset_params_to_defaults()
        check("reset: the option off, no partners, escalation 'off', no cap room",
              (qo.qfn_lattice.GetValue(), qo.lattice_partners.GetValue(), qo.lattice_escalation.GetStringSelection(),
               qo.lattice_cap_room.GetValue()) == (False, '', 'off', False))
        check("...its controls greyed again", not qo.lattice_partners.IsEnabled() and qo.extension.IsEnabled())
    finally:
        try:
            dlg.Destroy()
        except Exception:                                         # noqa: BLE001
            pass
    print(f"\nwork folder: {tmp}")
    if not keep and not FAILS:
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print(f"VERDICT: FAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    print(f"VERDICT: the Fanout tab's lattice option runs the CLI's command and the board after it carries the CLI's "
          f"copper and class (CLI {cli_secs:.0f} s, tab {gui_secs:.0f} s)")
    return 0


if __name__ == '__main__':
    sys.exit(main())
