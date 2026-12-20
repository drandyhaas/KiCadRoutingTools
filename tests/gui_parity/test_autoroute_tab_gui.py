#!/usr/bin/env python3
"""The Auto tab's Autorouter sub-tab against autoroute.py run by the CLI.

The tab runs py_router/autoroute.py as a subprocess on a snapshot of the
open board, shows its plan and steps from the AUTOROUTE_* lines, and "Apply
Result to Board" makes the open board match the result (result_apply). This
gate drives the REAL tab on a REAL headless RoutingDialog (nothing mocked but
the confirmation box, answered Yes) and checks:

  layout   the main notebook opens on page 0, "Auto", and the pages are
           tab_names.MAIN_PAGES ("Advanced", not "Advanced options"); the
           Auto sub-tabs are Autorouter, AI Routing, AI Placement, Labels
  run      the tab's checklist ends with every row terminal, in the states
           the CLI's own run reports for the same steps, and ships the same
           step with the same open-net and DRC grade
  progress while a step runs, its engine's progress (the KRT_PROGRESS lines
           the tab's KICAD_PROGRESS_LINES has each step print into its log,
           child_run.ProgressTail) shows in its row, in the status line and
           in the bar: the bar moves inside a step, not only between steps
  apply    after Apply the live board, saved as KiCad saves it (SaveBoard,
           project included), grades as the CLI's output does -- the same
           check_connected issues and check_drc violations -- with the same
           zones (net, layers, outline, fill), footprint poses, and tracks
           and vias
  failure  a step made to fail (KRT_AUTOROUTE_FAIL_STEPS) shows FAILED in
           its row, and its exit code and error in the box under the steps; a run
           whose every step fails says FAILED in the status and arms no
           Apply; Stop kills a run mid-route and says so

Board: kicad_files/splitflap_driver.kicad_pcb (a GND pour on B.Cu, then one
route pass; about 20 s a run). Needs KiCad python (wx + pcbnew); re-execs
into it like its siblings, and exits 77 with a SKIP: reason when there is
none -- never 0.

    python3 tests/gui_parity/test_autoroute_tab_gui.py [--keep DIR]
    python3 tests/gui_parity/test_autoroute_tab_gui.py --board B.kicad_pcb [--require-moves]
    python3 tests/gui_parity/test_autoroute_tab_gui.py --apply-check INPUT CLI_OUTPUT

--board runs the layout, run and apply arms on another board (the failure and
Stop arms stay with splitflap); --require-moves also asserts the run moved a
part and poured a zone, so poses and zones are really applied. On a board
with a bus the Plan pane lists its buses; where the bus step runs (its python
has OR-Tools) its row follows the step's events file -- the live line in the
Result column while it runs, the step's own rows in its details. The display
alone, run or not, is test_autoroute_tab_bus_progress.py's.

--apply-check skips the runs: it applies a CLI output to its input loaded as
the live board and compares as above, for a board too slow to run twice.

ipc-migration: the live board is the fake-IPC board (tests/gui_parity/
fake_ipc_board.py) -- a kipy Board stand-in over a COPY of the input, which
every commit flushes back to, so "saved as KiCad saves it" is the fake's
save_as (the file and its project). It proves everything above the socket,
not KiCad's own handling of the commit. Needs pcbnew, wx and kipy (KiCad's
python with kicad-python installed). What this front cannot do, and what the
gate grades instead (result_apply's docstring lists the gaps):
  - created tracks and vias take new uuids and go on in parse order, so the
    two uuid / track-order checks against the applied result are DROPPED;
  - pours are rebuilt from the result and KiCad refills them
    (`board.refill_zones()`, which the fake serves with pcbnew's own
    ZONE_FILLER), not copied with their fill: "the same zone fill as saved"
    against the CLI's file is ADAPTED to "the applied board's fill is KiCad's
    fill of the result" (the result refilled after a KiCad save), and Apply
    is checked to have asked for the refill;
  - the rules go into the project FILE (kipy cannot write the live design
    settings); the saved project is graded, which is that file.
"""
import glob
import json
import os
import subprocess
import sys
import tempfile
from collections import Counter

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from kicad_locate import path_version_key  # noqa: E402
del sys.path[0]
KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/"
    "Versions/Current/bin/python3",
    "/usr/bin/python3",
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"),
            key=path_version_key, reverse=True),
]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
RUN_TIMEOUT = 3600
FAILS = []
PARITY = {}                    # the numbers the run prints as PARITY: {...}


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail else ''),
          flush=True)
    if not ok:
        FAILS.append(name)


def _reexec_into_kicad():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        r = subprocess.run([cand, '-c', 'import pcbnew, wx, kipy'], capture_output=True)
        if r.returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)]
                                    + sys.argv[1:]).returncode)
    print("SKIP: no python with pcbnew + wx + kipy found (this gate needs KiCad's, "
          "with kicad-python installed)")
    sys.exit(77)


# ------------------------------------------------------------------ grading

def grade(board):
    """(check_connected issue count, its issue nets, check_drc violations)
    for BOARD, each checker as a fresh process, at the board's own recorded
    floors (its .kicad_pro), the KiCad cross-check off."""
    env = dict(os.environ, KICAD_NO_GRADE_RECONCILE='1')
    probe = ("import contextlib, io, json, sys\n"
             "sys.path.insert(0, sys.argv[1])\n"
             "from check_connected import run_connectivity_check\n"
             "with contextlib.redirect_stdout(io.StringIO()):\n"
             "    issues = run_connectivity_check(sys.argv[2], quiet=True)\n"
             "print('ISSUES: ' + json.dumps(sorted(str(i.get('net_name')) for i in issues)))\n")
    r = subprocess.run([sys.executable, '-X', 'utf8', '-c', probe,
                        os.path.join(REPO, 'py_router'), board],
                       capture_output=True, text=True, env=env)
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('ISSUES: ')), None)
    if r.returncode or line is None:
        raise AssertionError(f"BROKEN TEST: check_connected failed on {board}:\n"
                             f"{r.stdout[-1500:]}{r.stderr[-1500:]}")
    issues = json.loads(line[len('ISSUES: '):])
    jpath = board + '.drc.json'
    r = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(REPO, 'py_router', 'check_drc.py'), board,
                        '--quiet', '--json', jpath], capture_output=True, text=True, env=env)
    try:
        with open(jpath) as fh:
            drc = int(json.load(fh)['violations'])
    except (OSError, ValueError, KeyError) as e:
        raise AssertionError(f"BROKEN TEST: check_drc failed on {board} ({e}):\n"
                             f"{r.stdout[-1500:]}{r.stderr[-1500:]}")
    return len(issues), issues, drc


def board_facts(path):
    """The copper of the board at PATH as comparable multisets, coordinates in
    integer NANOMETRES (kicad_parser.mm_to_iu, the unit both files hold):
    tracks (endpoints, width, layer, net), vias (position, size, drill,
    layers, net), footprint poses (position, angle to 0.001 deg, side), and
    the board-level zones read through pcbnew (zone_facts)."""
    from kicad_parser import parse_kicad_pcb, mm_to_iu as nm
    pcb = parse_kicad_pcb(path)
    name = {nid: n.name for nid, n in pcb.nets.items()}
    poses = {ref: (nm(fp.x), nm(fp.y), round(float(fp.rotation or 0) % 360, 3), fp.layer)
             for ref, fp in pcb.footprints.items()}
    segs = Counter()
    for s in pcb.segments:
        if getattr(s, 'graphic', False):
            continue
        a, b = (nm(s.start_x), nm(s.start_y)), (nm(s.end_x), nm(s.end_y))
        segs[(min(a, b), max(a, b), nm(s.width), s.layer, name.get(s.net_id))] += 1
    vias = Counter((nm(v.x), nm(v.y), nm(v.size), nm(v.drill), tuple(v.layers or ()),
                    getattr(v, 'via_type', 'through'), name.get(v.net_id))
                   for v in pcb.vias)
    zones, fills, refills, uuids = zone_facts(path)
    return {'zones': zones, 'fills': fills, 'refills': refills, 'uuids': uuids,
            'poses': poses, 'tracks': segs, 'vias': vias}


def _poly_facts(ps):
    """(area in nm^2, sorted outline+hole vertex tuples) of a SHAPE_POLY_SET."""
    pts = []
    for i in range(ps.OutlineCount()):
        chains = [ps.Outline(i)] + [ps.Hole(i, h) for h in range(ps.HoleCount(i))]
        for ch in chains:
            pts.append(tuple(sorted((ch.CPoint(j).x, ch.CPoint(j).y)
                                    for j in range(ch.PointCount()))))
    return int(round(ps.Area())), tuple(sorted(pts))


def fill_facts(b):
    """{(net, layer): (area nm^2, vertices)} of the fills board B holds."""
    store = {}
    for z in b.Zones():
        for ly in z.GetLayerSet().Seq():
            key = (z.GetNetname(), b.GetLayerName(ly))
            a, v = _poly_facts(z.GetFilledPolysList(ly))
            old = store.get(key, (0, ()))
            store[key] = (old[0] + a, tuple(sorted(old[1] + v)))
    return store


def refill(b):
    """Refill every zone of pcbnew board B in place (what B does in KiCad)
    and return fill_facts."""
    import pcbnew
    zl = list(b.Zones())
    if zl:
        pcbnew.ZONE_FILLER(b).Fill(zl)
    return fill_facts(b)


def zone_facts(path):
    """Through pcbnew, with the board's own project: (zones, fills, refills,
    uuids). zones: each board-level zone's net, layers, outline and holes in
    nm and its fill settings. fills: the fill the FILE carries, per net and
    layer. refills: the fill after the board goes through a KiCad save and
    reload (which lists tracks by type, layer and uuid) and ZONE_FILLER
    refills every zone -- what a user gets on pressing B after saving.
    uuids: the uuids of its tracks, vias and zones."""
    import pcbnew
    import shutil
    b = pcbnew.LoadBoard(path)
    zones = Counter()
    for z in b.Zones():
        ol = z.Outline()
        zones[(z.GetNetname(), tuple(b.GetLayerName(ly) for ly in z.GetLayerSet().Seq()),
               _poly_facts(ol)[1], z.GetIsRuleArea(), z.GetAssignedPriority(),
               z.GetLocalClearance(), z.GetMinThickness(), int(z.GetPadConnection()),
               z.GetThermalReliefGap(), z.GetThermalReliefSpokeWidth())] += 1
    uuids = sorted([it.m_Uuid.AsString() for it in b.GetTracks()]
                   + [z.m_Uuid.AsString() for z in b.Zones()])
    fills = fill_facts(b)
    norm = path[:-len('.kicad_pcb')] + '.ksaved.kicad_pcb'
    pcbnew.SaveBoard(norm, b, aSkipSettings=True)
    pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
    if os.path.isfile(pro):
        shutil.copyfile(pro, norm[:-len('.kicad_pcb')] + '.kicad_pro')
    refills = refill(pcbnew.LoadBoard(norm))
    return zones, fills, refills, uuids


def project_rules(board):
    """{rule: mm} the board's sibling .kicad_pro declares -- the floors check_drc
    and KiCad grade at -- plus its Default class clearance as 'class:Default'."""
    with open(os.path.splitext(board)[0] + '.kicad_pro', encoding='utf-8') as fh:
        proj = json.load(fh)
    rules = (proj.get('board') or {}).get('design_settings', {}).get('rules') or {}
    out = {k: float(v) for k, v in rules.items()
           if k in ('min_clearance', 'min_track_width', 'min_via_diameter',
                    'min_through_hole_diameter', 'min_hole_to_hole',
                    'min_copper_edge_clearance', 'min_hole_clearance')
           and isinstance(v, (int, float))}
    for nc in (proj.get('net_settings') or {}).get('classes') or []:
        if nc.get('name') == 'Default' and isinstance(nc.get('clearance'), (int, float)):
            out['class:Default'] = float(nc['clearance'])
    return out


def events(text):
    out = []
    for line in text.splitlines():
        for tok in ('AUTOROUTE_PLAN', 'AUTOROUTE_STEP', 'AUTOROUTE_SUMMARY'):
            if line.startswith(tok + ': '):
                out.append((tok, json.loads(line[len(tok) + 2:])))
    return out


def terminal_states(evs):
    """{tag: terminal state} from AUTOROUTE_STEP payloads."""
    return {p['tag']: p['state'] for tok, p in evs
            if tok == 'AUTOROUTE_STEP' and p['state'] != 'running'}


def compare_saved(board, cli_out, gui_out, own_result=None, stats=None):
    """Save the live BOARD as KiCad saves it (project included) to GUI_OUT.

    Against the CLI's own run, CLI_OUT: the project floors, check_connected,
    check_drc, the zones, the poses, tracks and vias, to the nanometre.

    Against OWN_RESULT, the result file this Apply applied (the tab's own
    run's output; CLI_OUT itself for --apply-check): the same fill after a
    KiCad save and a refill. Two separate runs cannot meet it: every run of
    the router gives its new copper fresh random uuids, KiCad saves tracks
    sorted by uuid, and its zone filler is not order-free at the nanometre.
    So across the two runs the refill is printed with its difference, and
    asserted only on one file.

    ipc-migration: BOARD is the fake-IPC board, saved by kipy's save_as. The
    fill the live board holds is KiCad's refill of the pours Apply built (not
    the result's fill copied), so it is graded against the result's own fill
    after a KiCad refill; the uuid and track-order checks are dropped (new
    uuids, parse order: result_apply's documented IPC gaps). STATS is the
    Apply's own return (run_apply), which says how many pours it built."""
    os.makedirs(os.path.dirname(gui_out), exist_ok=True)
    board.save_as(gui_out, overwrite=True, include_project=True)   # kipy's save
    check("the saved board has its project",
          os.path.isfile(gui_out[:-len('.kicad_pcb')] + '.kicad_pro'))
    cli_rules, gui_rules = project_rules(cli_out), project_rules(gui_out)
    drift = {k: (v, gui_rules.get(k)) for k, v in cli_rules.items()
             if gui_rules.get(k) is None or abs(gui_rules[k] - v) > 1e-6}
    check("the saved project carries the result's rule floors and Default class",
          cli_rules and not drift, f"cli {cli_rules}; differ {drift}")
    cli_g, gui_g = grade(cli_out), grade(gui_out)
    print(f"  CLI: {cli_g[0]} connectivity issue(s), {cli_g[2]} DRC; "
          f"GUI: {gui_g[0]} issue(s), {gui_g[2]} DRC", flush=True)
    check("check_connected: the same issues", cli_g[:2] == gui_g[:2],
          f"cli {cli_g[1]} gui {gui_g[1]}")
    check("check_drc: the same violation count", cli_g[2] == gui_g[2],
          f"cli {cli_g[2]} gui {gui_g[2]}")
    cf, gf = board_facts(cli_out), board_facts(gui_out)
    check("the same zones (net, layers, outline and holes to the nm, fill settings)",
          cf['zones'] == gf['zones'] and len(cf['zones']) > 0,
          f"{sum(cf['zones'].values())} cli, {sum(gf['zones'].values())} gui; "
          f"only cli {list((cf['zones'] - gf['zones']).keys())[:2]}")
    # ipc-migration: main checks `cf['fills'] == gf['fills']` here, the fill
    # copied with the zone. This front builds the pours and KiCad refills
    # them, so the live fill is graded below against the result's refill.
    added = ((stats or {}).get('zones') or {}).get('added')
    check("Apply asked KiCad to refill the pours it built",
          added is not None and (getattr(board, 'refill_calls', 0) > 0 or not added),
          f"{added} zone(s) added, refill_zones called "
          f"{getattr(board, 'refill_calls', 0)} time(s)")
    moved = [k for k in cf['poses'] if cf['poses'][k] != gf['poses'].get(k)]
    check("the same footprint poses, to the nm", not moved and len(cf['poses']) == len(gf['poses']),
          f"{len(moved)} differ: " + "; ".join(f"{k} cli {cf['poses'][k]} gui {gf['poses'].get(k)}"
                                               for k in moved[:4]))
    check("the same tracks, to the nm", cf['tracks'] == gf['tracks'],
          f"cli {sum(cf['tracks'].values())} gui {sum(gf['tracks'].values())}, "
          f"{sum((cf['tracks'] - gf['tracks']).values())} only in the CLI's, "
          f"{sum((gf['tracks'] - cf['tracks']).values())} only in the GUI's")
    check("the same vias, to the nm", cf['vias'] == gf['vias'],
          f"cli {sum(cf['vias'].values())} gui {sum(gf['vias'].values())}")
    cli_refill = sum(v[0] for v in cf['refills'].values())
    gui_refill = sum(v[0] for v in gf['refills'].values())
    print(f"  refill after a KiCad save, CLI run vs this Apply: {cli_refill} vs "
          f"{gui_refill} nm^2 (difference {gui_refill - cli_refill})", flush=True)

    own = own_result or cli_out
    of = cf if own == cli_out else board_facts(own)
    # ipc-migration: DROPPED "the same track, via and zone uuids as the
    # applied result" and "the live board holds its tracks and vias in the
    # result file's order": kipy gives a created item a new uuid and takes
    # no insertion order (result_apply's first IPC gap). Shown, not graded:
    print(f"  uuids: {len(set(of['uuids']) & set(gf['uuids']))} of "
          f"{len(of['uuids'])} of the result's kept (IPC gives created items new "
          f"uuids)", flush=True)
    # ipc-migration: KiCad refills the pours at the LIVE board's rules -- the
    # result's go into the project file and take effect on a project reload
    # (result_apply's last IPC gap) -- so the fill as saved is only graded to
    # be there; the result's fill is graded after the reload and a refill.
    check("the live board's pours are filled (KiCad's refill)",
          set(gf['fills']) == set(of['refills'])
          and all(v[0] > 0 for v in gf['fills'].values()),
          f"live {[(k, v[0]) for k, v in gf['fills'].items()]} "
          f"result's pours {sorted(of['refills'])}")
    # Main asserts this one to the nm and vertex. Here the created copper has
    # new uuids (the first IPC gap), so KiCad's save orders it differently
    # from the result file and its filler is not order-free at the nm (the
    # cross-run case above): graded per net and layer on area, to a part in
    # 1e6 -- a pour filled at other rules, or not at all, is percents off.
    rel = {k: (abs(gf['refills'].get(k, (0,))[0] - v[0]) / v[0] if v[0] else 1.0)
           for k, v in of['refills'].items()}
    check("the same fill as the applied result after a KiCad save and a refill, per "
          "net and layer (area, to 1e-6)",
          set(of['refills']) == set(gf['refills']) and rel
          and all(r <= 1e-6 for r in rel.values())
          and any(v[0] for v in of['refills'].values()),
          f"result {[(k, v[0]) for k, v in of['refills'].items()]} "
          f"applied {[(k, v[0]) for k, v in gf['refills'].items()]} rel {rel}")
    PARITY.update({'zones': sum(cf['zones'].values()),
                   'fill_saved_mm2': round(sum(v[0] for v in cf['fills'].values()) / 1e12, 3),
                   'refill_cli_nm2': cli_refill, 'refill_gui_nm2': gui_refill,
                   'refill_vs_own_result_equal': of['refills'] == gf['refills'],
                   'refill_vs_own_result_rel': {'/'.join(k): r for k, r in rel.items()},
                   'issues': (cli_g[0], gui_g[0]), 'drc': (cli_g[2], gui_g[2]),
                   'tracks': (sum(cf['tracks'].values()), sum(gf['tracks'].values())),
                   'vias': (sum(cf['vias'].values()), sum(gf['vias'].values())),
                   'poses_compared': len(cf['poses'])})
    print("PARITY: " + json.dumps(PARITY, sort_keys=True), flush=True)
    return cli_g, gui_g


def apply_check(src, cli_out, tmp):
    """--apply-check: no run, Apply alone. Load SRC as the live board, apply
    the CLI's CLI_OUT to it through result_apply (what the tab's Apply
    calls), save and compare -- for a board too slow to run here twice.

    ipc-migration: the live board is the fake-IPC board over a COPY of SRC
    (it writes every commit back to its file)."""
    import wx
    sys.path.insert(0, REPO)
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    sys.path.insert(0, os.path.join(REPO, 'tests', 'gui_parity'))
    from copy_board import copy_board
    from fake_ipc_board import install as install_fake_board
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    live = os.path.join(tmp, 'live', 'board.kicad_pcb')
    os.makedirs(os.path.dirname(live), exist_ok=True)
    copy_board(src, live)
    board = install_fake_board(live)
    from kicad_routing_plugin.result_apply import plan_apply, run_apply
    plan = plan_apply(board, cli_out)
    print("\n\n".join(plan.lines()), flush=True)
    stats = run_apply(board, plan)
    print(f"  applied: {stats}", flush=True)
    compare_saved(board, cli_out, os.path.join(tmp, 'gui', 'applied.kicad_pcb'),
                  stats=stats)
    if FAILS:
        print(f"VERDICT: FAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    print("VERDICT: Apply makes the live board grade as the CLI's output")
    return 0


# --------------------------------------------------------------------- run

def run(keep, board_file=BOARD, require_moves=False):
    import wx
    sys.path.insert(0, REPO)
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    sys.path.insert(0, os.path.join(REPO, 'tests', 'gui_parity'))
    from copy_board import copy_board
    from fake_ipc_board import (install as install_fake_board,
                                build_pcb_data_like_ipc)
    import autoroute as AR

    tmp = keep or tempfile.mkdtemp(prefix='krt_autoroute_gate_')
    os.makedirs(tmp, exist_ok=True)
    src = os.path.join(tmp, 'in', 'board.kicad_pcb')
    os.makedirs(os.path.dirname(src), exist_ok=True)
    copy_board(board_file, src)

    # ---- the CLI, on the same file the dialog opens
    print("CLI: autoroute.py", flush=True)
    cli_out = os.path.join(tmp, 'cli', 'routed.kicad_pcb')
    os.makedirs(os.path.dirname(cli_out), exist_ok=True)
    env = {k: v for k, v in os.environ.items() if k != AR.FAIL_STEPS_ENV}
    r = subprocess.run([sys.executable, '-u', '-X', 'utf8',
                        os.path.join(REPO, 'py_router', 'autoroute.py'), src, cli_out],
                       capture_output=True, text=True, timeout=RUN_TIMEOUT, env=env)
    if r.returncode != 0 or not os.path.isfile(cli_out):
        raise AssertionError(f"BROKEN TEST: the CLI run failed (rc={r.returncode}):\n"
                             f"{r.stdout[-2000:]}{r.stderr[-2000:]}")
    with open(os.path.join(os.path.dirname(cli_out), "autoroute_stdout.log"), "w") as fh:
        fh.write(r.stdout)
    cli_ev = events(r.stdout)
    cli_summary = [p for tok, p in cli_ev if tok == 'AUTOROUTE_SUMMARY'][-1]

    # ---- the dialog
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    asked = []
    asked_styles = []

    def _yes(msg, *a, **k):
        asked.append(msg)
        asked_styles.append(a[1] if len(a) > 1 else k.get('style', 0))
        return wx.YES
    wx.MessageBox = _yes
    # ipc-migration: the open board is the fake-IPC board over a COPY of the
    # input (every commit is written back to its file, so SRC stays the
    # input the CLI routed), and the dialog is routing_dialog's.
    live = os.path.join(tmp, 'live', 'board.kicad_pcb')
    os.makedirs(os.path.dirname(live), exist_ok=True)
    copy_board(src, live)
    board = install_fake_board(live)
    from kicad_routing_plugin.routing_dialog import RoutingDialog
    from kicad_routing_plugin.tab_names import MAIN_PAGES, AUTO_SUBTABS
    from wx_pump import run_until
    dlg = RoutingDialog(None, build_pcb_data_like_ipc(live), live)
    try:
        print("layout", flush=True)
        nb = dlg.notebook
        pages = [nb.GetPageText(i) for i in range(nb.GetPageCount())]
        check("main page 0 is Auto", pages[:1] == ['Auto'], pages)
        check("main pages, left to right", tuple(pages) == MAIN_PAGES, pages)
        check("'Advanced options' is now 'Advanced'",
              'Advanced' in pages and 'Advanced options' not in pages, pages)
        check("a fresh dialog opens on the Auto page", nb.GetSelection() == 0,
              f"selection {nb.GetSelection()}")
        sub = [dlg.ai_notebook.GetPageText(i) for i in range(dlg.ai_notebook.GetPageCount())]
        check("Auto sub-tabs: Autorouter, AI Routing, AI Placement, Labels",
              tuple(sub) == AUTO_SUBTABS == ('Autorouter', 'AI Routing', 'AI Placement',
                                             'Labels'), sub)
        check("the sub-tab panels are the dialog's tabs",
              [dlg.ai_notebook.GetPage(i) for i in range(4)]
              == [dlg.autoroute_tab, dlg.ai_tab, dlg.placement_tab, dlg.labels_tab])

        tab = dlg.autoroute_tab

        def drive(fail_steps=None, stop_at=None):
            if fail_steps:
                os.environ[AR.FAIL_STEPS_ENV] = fail_steps
            else:
                os.environ.pop(AR.FAIL_STEPS_ENV, None)
            try:
                tab._on_run(None)
                if not tab.is_running():
                    raise AssertionError(f"BROKEN TEST: the tab did not start: "
                                         f"{tab.status_text.GetValue()}")
                if stop_at:
                    run_until(lambda: any(rw.get('tag') == stop_at
                                          and rw.get('state') == 'running'
                                          for rw in tab.rows) or not tab.is_running(),
                              RUN_TIMEOUT)
                    tab._on_stop(None)
                ok = run_until(lambda: not tab.is_running(), RUN_TIMEOUT)
                if not ok:
                    tab._on_stop(None)
                    run_until(lambda: not tab.is_running(), 30)
                    raise AssertionError("BROKEN TEST: the tab's run timed out")
            finally:
                os.environ.pop(AR.FAIL_STEPS_ENV, None)

        # (the bus step's live line, as the tab polls its events file: recorded while it runs)
        lives = []
        poll_ = tab._poll_tails

        steps_live = []                 # (tag, live line, its fraction, the status line, the bar) of any other step

        def _rec_poll():
            changed = poll_()
            for rw in tab.rows:
                if rw.get('tag') == 'bus' and rw.get('state') == 'running' and rw.get('live'):
                    lives.append((rw['live'], tab._row_result(rw)))
                elif rw.get('ptail') is not None and rw.get('state') == 'running' and rw.get('live'):
                    tab._update_status()
                    c_ = tab._counts()
                    ended = int(100 * (c_['done'] + c_['failed'] + c_['skipped']) / (len(tab.rows) or 1))
                    steps_live.append((rw['tag'], rw['live'], rw.get('frac'), tab.status_text.GetValue(),
                                       tab.progress_bar.GetValue() - ended))
            return changed
        tab._poll_tails = _rec_poll

        # ---- a clean run
        print("tab: run", flush=True)
        drive()
        tab._poll_tails = poll_
        gui_ev = events(open(os.path.join(tab.workdir, 'autoroute.log')).read())
        check("the run exits 0", tab.returncode == 0,
              f"rc={tab.returncode}; {tab.status_text.GetValue()}")
        check("the plan came first and filled the Plan pane",
              tab.plan is not None and 'Design rules' in tab.plan_text.GetValue())
        bi = next((i for i, rw in enumerate(tab.rows) if rw.get('tag') == 'bus'), None)
        brow = tab.rows[bi] if bi is not None else {}
        if ((tab.plan or {}).get('bus') or {}).get('buses'):
            check("the Plan pane lists the bus step's buses",
                  'Buses (the bus step' in tab.plan_text.GetValue(), tab.plan_text.GetValue()[-400:])
        if brow.get('state') == 'skipped':
            print("  (the bus step did not run in this python -- "
                  + str(brow.get('result'))[:90] + " -- its live display is "
                  "test_autoroute_tab_bus_progress.py's)", flush=True)
        elif brow:
            # (a bus step that ran: its row followed the step's events file)
            tail = brow.get('tail')
            check("the bus row followed the step's events file",
                  tail is not None and tail.model.events > 0 and tail.path == brow.get('events'),
                  f"{brow.get('events')} {tail.model.events if tail else None}")
            check("while it ran, its Result column showed the live line (latest event, gauges)",
                  lives and all(res == live for live, res in lives)
                  and any('group stages' in live for live, _r in lives), lives[-3:])
            if bi is not None:
                tab._show_row(bi)
            check("its details list the step's own rows",
                  "the bus step's progress" in tab._detail_value, tab._detail_value[:600])
            check("once it ended, no row of the step is left running",
                  tail is not None and not any(r_['state'] == 'running' for r_ in tail.model.rows.values()))
        states = {rw['tag']: rw['state'] for rw in tab.rows}
        check("every checklist row ends terminal",
              all(st in ('done', 'failed', 'skipped') for st in states.values()), states)
        check("the rows' states are the CLI's",
              states == terminal_states(cli_ev), f"tab {states} cli {terminal_states(cli_ev)}")
        check("the rows' states are the tab's own events",
              states == terminal_states(gui_ev), f"{terminal_states(gui_ev)}")
        s = tab.summary or {}
        check("ships the step the CLI ships, at its grade",
              (s.get('final_tag'), s.get('open'), s.get('drc'))
              == (cli_summary.get('final_tag'), cli_summary.get('open'), cli_summary.get('drc')),
              f"tab {s.get('final_tag'), s.get('open'), s.get('drc')} cli "
              f"{cli_summary.get('final_tag'), cli_summary.get('open'), cli_summary.get('drc')}")
        shipped = [i for i, rw in enumerate(tab.rows) if rw['tag'] == s.get('final_tag')]
        check("the shipped row says so",
              shipped and tab.step_list.GetItemText(shipped[0], 2) == 'done, shipped',
              tab.step_list.GetItemText(shipped[0], 2) if shipped else 'no row')
        check("the summary says what Apply brings",
              'Apply makes the open board match it' in tab.info_text.GetValue(),
              tab.info_text.GetValue())
        skipped = [rw for rw in tab.rows if rw['state'] == 'skipped']
        check("a skipped row says why",
              all(rw.get('result', '').startswith('skipped: ') and len(rw['result']) > 9
                  for rw in skipped), [rw.get('result') for rw in skipped])
        check("Apply armed", tab.apply_btn.IsEnabled())

        print("tab: progress", flush=True)
        check("a running step's engine progress reached its row (its KRT_PROGRESS lines)",
              len(steps_live) >= 2 and any(fr for _t, _l, fr, _s, _b in steps_live), steps_live[:4])
        check("...the status line, after the step's name",
              any(f"running {tg} (" in st and f": {lv}" in st for tg, lv, _f, st, _b in steps_live), steps_live[:4])
        check("...and the bar, inside the step: past the steps that ended",
              any(fr and past > 0 for _t, _l, fr, _s, past in steps_live), steps_live[:4])

        print("tab: apply", flush=True)
        from kicad_routing_plugin.result_apply import plan_apply
        unticked = "\n".join(plan_apply(board, s['output'], fix_drc=False).lines())
        check("with 'Fix DRC settings' unticked, Apply says it leaves the rules (#693)",
              'Design rules: not changed' in unticked, unticked[-300:])
        check("the dialog's box is ticked, so this Apply lowers the rules",
              dlg.fix_drc_check.GetValue())
        tab._on_apply(None)
        check("Apply asked first, naming the zones and copper",
              asked and 'Zones:' in asked[-1] and 'Tracks and vias:' in asked[-1],
              asked[-1][:300] if asked else 'not asked')
        # Applied, the board IS the result: a second Apply has nothing to do,
        # says so, and offers OK alone rather than a Continue? question.
        from kicad_routing_plugin.result_apply import NOTHING_TO_CHANGE
        again = plan_apply(board, s['output'])
        check("after Apply, the same result has nothing to change",
              not again.has_changes and again.lines() == [NOTHING_TO_CHANGE],
              "\n".join(again.lines())[:300])
        tab._on_apply(None)
        check("a second Apply says nothing changes, with OK alone",
              asked[-1] == NOTHING_TO_CHANGE
              and not (asked_styles[-1] & wx.YES_NO) and (asked_styles[-1] & wx.OK),
              f"{asked[-1][:120]!r} style={asked_styles[-1]}")
        compare_saved(board, cli_out, os.path.join(tmp, 'gui', 'routed.kicad_pcb'),
                      own_result=s['output'], stats=getattr(tab, 'last_apply_stats', None))
        before = board_facts(src)['poses']
        after = board_facts(cli_out)['poses']
        moved_by_run = sorted(k for k in after if after[k] != before.get(k))
        PARITY['parts_moved_by_run'] = moved_by_run
        print("PARITY: " + json.dumps(PARITY, sort_keys=True), flush=True)
        if require_moves:
            check("the run moved parts, so Apply's poses are exercised", moved_by_run,
                  ", ".join(moved_by_run) or "no part moved")
            check("the run poured zones, so Apply's zones are exercised",
                  PARITY.get('zones', 0) > 0)
        if board_file != BOARD:
            # The failure, outright-failure and Stop arms do not depend on the
            # board, and re-running a big board three more times buys nothing.
            return _verdict(tmp)

        # ---- one step made to fail
        print("tab: a failing step", flush=True)
        drive(fail_steps='planes')
        rows = {rw['tag']: (i, rw) for i, rw in enumerate(tab.rows)}
        i, planes = rows.get('planes', (None, {}))
        check("the failed step's row says FAILED",
              planes.get('state') == 'failed' and i is not None
              and tab.step_list.GetItemText(i, 2) == 'FAILED',
              f"{planes.get('state')}")
        check("its row names the exit code", 'exit code 3' in (planes.get('result') or ''),
              planes.get('result'))
        if i is not None:
            tab.step_list.SetItemState(i, wx.LIST_STATE_SELECTED, wx.LIST_STATE_SELECTED)
            tab._show_row(i)
        detail = tab.info_text.GetValue()
        check("the box under the steps shows its exit code and error",
              'exit code 3' in detail and AR.FAIL_STEP_MESSAGE in detail, detail[:400])
        check("that box still leads with the run's summary",
              detail.startswith('Ships ') and detail.index('Ships ') < detail.index('exit code 3'),
              detail[:200])
        check("the chain went on: route done", rows.get('route', (0, {}))[1].get('state') == 'done')

        # ---- every step fails
        print("tab: a run that fails outright", flush=True)
        drive(fail_steps='planes,route')
        st = tab.status_text.GetValue()
        check("the status says FAILED with the exit code",
              'FAILED' in st and 'exit code 1' in st, st)
        check("no Apply after a failed run", not tab.apply_btn.IsEnabled())

        # ---- Stop
        print("tab: stop mid-route", flush=True)
        drive(stop_at='route')
        check("Stop ends the run and says so",
              not tab.is_running() and tab.status_text.GetValue().startswith('Stopped'),
              tab.status_text.GetValue())
        check("no Apply after a stopped run", not tab.apply_btn.IsEnabled())
    finally:
        dlg.Destroy()
        try:
            wx.GetApp().ProcessPendingEvents()
        except Exception:                                       # noqa: BLE001
            pass
    return _verdict(tmp)


def _verdict(tmp):
    print(f"\nwork: {tmp}")
    if FAILS:
        print(f"VERDICT: FAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    print("VERDICT: the Autorouter tab runs autoroute.py and Apply matches the CLI")
    return 0


def main():
    try:
        import pcbnew  # noqa: F401
        import wx  # noqa: F401
        import kipy  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    keep = None
    if '--keep' in sys.argv:
        keep = os.path.abspath(sys.argv[sys.argv.index('--keep') + 1])
    if '--apply-check' in sys.argv:
        i = sys.argv.index('--apply-check')
        src, out = (os.path.abspath(a) for a in sys.argv[i + 1:i + 3])
        sys.exit(apply_check(src, out, keep or tempfile.mkdtemp(prefix='krt_apply_')))
    board_file = BOARD
    if '--board' in sys.argv:
        board_file = os.path.abspath(sys.argv[sys.argv.index('--board') + 1])
    sys.exit(run(keep, board_file, require_moves='--require-moves' in sys.argv))


if __name__ == '__main__':
    main()
