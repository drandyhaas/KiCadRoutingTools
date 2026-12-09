#!/usr/bin/env python3
"""Both fronts draw the same via for the same board and settings.

The CLIs fill an omitted `--via-size` / `--via-drill` from the board's
Default net class and THEN run `enforce_fab_floors`, so a class via whose
drill is below the physical fab floor is pinned up and its size grown to keep
the board's declared `min_via_annular_width` (#2113). The GUI's
`_effective_via_size` returned before any of that unless BOTH via override
boxes were checked, so the same board drew a smaller via from the GUI -- one
whose ring the board grades short. Both now call
`fab_tiers.resolve_via_pair`.

Driven through the REAL dialog (headless), against the via route.py hands
`batch_route` (`KICAD_DUMP_BATCH_KWARGS`, which dumps and returns before
routing) on the same board file, for:

  1. the class via (no override): drill below the floor, declared ring held;
  2. the same with a declared ring wider than the class via's own;
  3. only the drill given (`--via-drill` / its box), the size from the class;
  4. both given, as a plan step sets them -- and the same EXPLICIT pair on
     a board declaring a ring above the pair's own (0.10 against 0.075):
     the explicit pair holds its own ring (0.30), while the class pair of
     case 2 holds the declared one (0.35);
  5. a project declaring a ring, the writeback off: the ring is still the
     project's DECLARED one, so both fronts hold it (on this branch the
     GUI's only source for "declared" is the project file, #2113's port);
  6. a project declaring no ring, the writeback off under the default
     escalation: the CLI's floors hold no board ring, so neither may the
     GUI -- and under `board` they hold KiCad's factory ring, which KiCad
     grades the unchanged project at, so the GUI holds it too.

The route, diff-pair, planes and fanout tabs' configs are all compared.

ipc-migration: the dialog is this branch's `routing_dialog.RoutingDialog`
(main's `swig_gui`) over the fake-IPC board (`tests/gui_parity/
fake_ipc_board.py`), its PCBData from `build_pcb_data_like_ipc`. kipy has no
live design-settings read, so this front reads the Default class off
`pcb_data.netclass_params` (the kipy builder fills it from the sibling
.kicad_pro) and `_board_via_ring` reads "declared" off that project
(`fix_kicad_drc_settings.project_rules`) where main asked the live board
(`live_declared_rules`). The precondition that the live board loaded the
staged class via therefore reads `pcb_data.netclass_params` rather than
pcbnew's net settings. Every case runs on this front.

    python3 tests/gui_parity/test_via_pair_parity_gui.py
"""
import json
import os
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _sub in ('', 'py_router', 'py_tools', os.path.join('tests', 'gui_parity')):
    sys.path.insert(0, os.path.join(REPO, _sub))

# 2-layer, and it carries a project to declare the class and the ring in
SRC = os.path.join(REPO, 'tests', 'fixtures', 'run25', 'esp_prog_placed.kicad_pcb')

# (label, declared ring (None: undeclared), CLI flags, plan params, GUI
#  controls, expected (size, drill))
CASES = (
    ('class via, declared ring held', 0.075, [], {}, {}, (0.30, 0.15)),
    ('class via, wider declared ring', 0.10, [], {}, {}, (0.35, 0.15)),
    ('drill given, size from the class', 0.075, ['--via-drill', '0.1'],
     {'via_drill': 0.1}, {}, (0.30, 0.15)),
    ('both given', 0.075, ['--via-size', '0.25', '--via-drill', '0.1'],
     {'via_size': 0.25, 'via_drill': 0.1}, {}, (0.30, 0.15)),
    ('both given, wider declared ring', 0.10,
     ['--via-size', '0.25', '--via-drill', '0.1'],
     {'via_size': 0.25, 'via_drill': 0.1}, {}, (0.30, 0.15)),
    ('wider declared ring, writeback off', 0.10, ['--no-fix-drc-settings'],
     {}, {'fix_drc_check': False}, (0.35, 0.15)),
    ('no declared ring, writeback off', None, ['--no-fix-drc-settings'], {},
     {'fix_drc_check': False}, (0.25, 0.15)),
    ('no declared ring, writeback off, board', None,
     ['--no-fix-drc-settings', '--escalation', 'board'],
     {'escalation': 'board'}, {'fix_drc_check': False}, (0.35, 0.15)),
)

FAILS = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}"
          f"{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def stage(td, ring):
    """A copy of the fixture whose Default class via is 0.25/0.10 -- the
    drill below the 0.15 physical floor -- and whose project declares
    `ring` as min_via_annular_width (and no via minimum above the class)."""
    from copy_board import copy_board
    d = os.path.join(td, f'ring{ring}')
    os.makedirs(d)
    dst = os.path.join(d, 'board.kicad_pcb')
    copy_board(SRC, dst)
    pro = os.path.join(d, 'board.kicad_pro')
    with open(pro, encoding='utf-8') as fh:
        proj = json.load(fh)
    for c in proj['net_settings']['classes']:
        if c.get('name') == 'Default':
            c['via_diameter'], c['via_drill'] = 0.25, 0.10
    rules = proj['board']['design_settings']['rules']
    rules.update(min_via_diameter=0.2, min_via_drill=0.1)
    if ring is None:
        rules.pop('min_via_annular_width', None)
    else:
        rules['min_via_annular_width'] = ring
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump(proj, fh, indent=2)
    return dst


def cli_via(board, flags, td):
    """The (via_size, via_drill) route.py hands batch_route."""
    dump = os.path.join(td, 'kwargs.json')
    if os.path.exists(dump):
        os.remove(dump)
    out = os.path.join(td, 'out.kicad_pcb')
    env = dict(os.environ, KICAD_DUMP_BATCH_KWARGS=dump)
    env.pop('KICAD_DUMP_BATCH_KWARGS_CONTINUE', None)
    r = subprocess.run(
        [sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'),
         board, out, '--nets', 'GND'] + flags,
        capture_output=True, text=True, encoding='utf-8', errors='replace',
        cwd=REPO, env=env, timeout=600)
    if not os.path.isfile(dump):
        raise AssertionError(f'route.py wrote no kwargs dump (exit '
                             f'{r.returncode}):\n{r.stdout[-3000:]}\n'
                             f'{r.stderr[-3000:]}')
    with open(dump, encoding='utf-8') as fh:
        got = json.load(fh)
    return got['via_size'], got['via_drill']


def gui_vias(board_path, params, controls):
    """{tab: (via_size, via_drill)} from the real dialog on `board_path`,
    after a plan step carrying `params` and `controls` set by hand."""
    import kicad_ipc_adapter
    from fake_ipc_board import install as install_fake_board, build_pcb_data_like_ipc
    # routing_dialog.py is this branch's swig_gui.py (renamed by the IPC port).
    from kicad_routing_plugin import ai_plan, routing_dialog
    install_fake_board(board_path)
    if kicad_ipc_adapter.get_board_full_path() != board_path:
        raise AssertionError('BROKEN TEST: the fake board does not answer '
                             'get_board_full_path with the staged board, so '
                             '_board_via_ring would read some other project')
    pcb_data = build_pcb_data_like_ipc(board_path)
    nc = pcb_data.netclass_params.get('Default') or {}
    live = (nc.get('via_size'), nc.get('via_drill'))
    if live != (0.25, 0.10):
        raise AssertionError(f'the live board did not load the staged '
                             f'class via 0.25/0.10 (got {live}); this '
                             f'gate would prove nothing')
    dlg = routing_dialog.RoutingDialog(None, pcb_data, board_path)
    try:
        dlg.reset_params_to_defaults()
        ai_plan.apply_step_params({'action': 'route', 'params': params}, dlg)
        for name, value in controls.items():
            getattr(dlg, name).SetValue(value)
        route = dlg._build_routing_config([], ['F.Cu', 'B.Cu'])
        out = {'route': (route['via_size'], route['via_drill'])}
        for tab in ('differential_tab', 'planes_tab', 'fanout_tab'):
            sp = getattr(dlg, tab).get_shared_params()
            out[tab] = (sp['via_size'], sp['via_drill'])
    finally:
        dlg.Destroy()
    return out


def main():
    try:
        import wx
        import kipy  # noqa: F401
    except ImportError as exc:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f'ERROR: KiCad Python with wx + kipy is required: {exc}')
        return 2
    app = wx.App(False)
    wx.Log.SetActiveTarget(wx.LogStderr())
    assert app is not None
    with tempfile.TemporaryDirectory(prefix='krt-viapair-') as td:
        boards = {}
        for label, ring, flags, params, controls, want in CASES:
            print(f'{label} (declared ring {ring})')
            if ring not in boards:
                boards[ring] = stage(td, ring)
            cli = cli_via(boards[ring], flags, td)
            gui = gui_vias(boards[ring], params, controls)
            close = (lambda a, b: abs(a[0] - b[0]) < 1e-9
                     and abs(a[1] - b[1]) < 1e-9)
            check(f'CLI draws {want[0]}/{want[1]}', close(cli, want), cli)
            for tab, got in gui.items():
                check(f'GUI {tab} matches the CLI {cli[0]}/{cli[1]}',
                      close(got, cli), got)
    if FAILS:
        print(f'\nFAIL ({len(FAILS)})')
        return 1
    print('\nPASS: both fronts draw the same via pair')
    return 0


if __name__ == '__main__':
    sys.exit(main())
