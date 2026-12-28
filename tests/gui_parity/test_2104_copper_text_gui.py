#!/usr/bin/env python3
"""#2104 CLI/GUI parity: board text on copper is moved to the same layer by
both fronts.

The CLI writer (`kicad_writer.move_copper_text_to_silkscreen`) works on file
text; the GUI's apply step (`RoutingDialog._move_copper_text_to_silkscreen`,
then `gui_utils.move_copper_graphics_to_silkscreen_board`, in the order the
apply path calls them) works on the live pcbnew board. Before #2104 they
disagreed both ways: the CLI missed inner-layer and knockout text, the GUI
missed inner-layer text and handled a text box only as a graphic.

The gate puts one text of each kind on an in-repo board (inner `gr_text`,
inner `gr_text_box`, knockout text on F.Cu and B.Cu, a `gr_text_box` on B.Cu,
and the plain F.Cu control), with its inner layer RENAMED so the GUI's
layer-name lookup is exercised. It then
  * writes the CLI result and loads it in pcbnew,
  * loads the input in pcbnew and runs the GUI's apply-step movers,
and asserts, per text uuid, that both boards carry the text on the same
layer with the same knockout flag, that the layer is the expected one, and
that no text is left on a copper layer. Then it saves the GUI board and
checks KiCad reads it back the same way.

Then it drives the REAL apply of every tab that lays copper on a headless
RoutingDialog (no routing: empty results), with the shared "Move copper text
to silkscreen" box checked and unchecked: the Route tab's
`_apply_results_to_board_body`, the Planes tab's (with the config its own run
would have stored, `_build_mode_config`, the one assembly point), the
Differential tab's `_apply_results_to_board` and the Fanout tab's
`_apply_fanout_results`. Checked, each must land every
text where the CLI writer does (the CLI plane writer, plane_io, moves text
unconditionally, as do route_diff.py's and the fanout writers); unchecked,
each must leave every text where it was.

Needs KiCad's pcbnew; exits 2 (NOT a pass) when none is found.

    python3 tests/gui_parity/test_2104_copper_text_gui.py
"""
import glob
import os
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from kicad_locate import path_version_key  # noqa: E402
del sys.path[0]    # main() orders its own sys.path below

KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3",
    "/usr/bin/python3",
    os.path.expandvars(r"C:\Program Files\KiCad\bin\python.exe"),
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"),
           key=path_version_key, reverse=True),
]
FAILS = []

BOARD = os.path.join(REPO, 'kicad_files', 'qfn_csi_underpad_diff.kicad_pcb')
TAIL = '(effects (font (size 1.5 1.5) (thickness 0.3)))'
# uuid suffix -> (block, expected canonical layer, expected knockout)
TEXTS = {
    '01': ('(gr_text "INNER" (at 16 23.5 0) (layer "In1.Cu") (uuid "{u}") ' + TAIL + ')',
           'Cmts.User', False),
    '02': ('(gr_text_box "BOX" (start 11 22.5) (end 21 24.5) (layer "In2.Cu") '
           '(uuid "{u}") ' + TAIL + ' (border no))', 'Cmts.User', False),
    '03': ('(gr_text "KO" (at 16 26 0) (layer "F.Cu" knockout) (uuid "{u}") ' + TAIL + ')',
           'F.SilkS', True),
    '04': ('(gr_text "PLAIN" (at 16 28 0) (layer "F.Cu") (uuid "{u}") ' + TAIL + ')',
           'F.SilkS', False),
    '05': ('(gr_text_box "BACK" (start 11 30) (end 21 32) (layer "B.Cu") '
           '(uuid "{u}") ' + TAIL + ' (border no))', 'B.SilkS', False),
    '06': ('(gr_text "KOB" (at 16 34 0) (layer "B.Cu" knockout) (uuid "{u}") ' + TAIL + ')',
           'B.SilkS', True),
}
# ...and of a part: its text on either face and on an inner layer, a field drawn on the board
PART = {
    '07': ('(fp_text user "+" (at 1 4.5 0) (unlocked yes) (layer "F.Cu") (uuid "{u}") ' + TAIL + ')', 'F.SilkS', False),
    '08': ('(fp_text user "4" (at 3 0 0) (layer "B.Cu" knockout) (uuid "{u}") ' + TAIL + ')', 'B.SilkS', True),
    '09': ('(fp_text user "in" (at 3 0 0) (layer "In1.Cu") (uuid "{u}") ' + TAIL + ')', 'Cmts.User', False),
    '10': ('(property "Reference" "TX1" (at 0 2 0) (layer "F.Cu") (uuid "{u}") ' + TAIL + ')', 'F.SilkS', False),
}
HIDDEN = '(property "Value" "none" (at 0 3 0) (layer "F.Cu") (hide yes) (uuid "{u}") ' + TAIL + ')'
BOARD_TEXTS = dict(TEXTS)
TEXTS.update(PART)


def _uuid(k):
    return '0c0ffee0-0000-4000-8000-0000000021' + k


def _reexec():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import pcbnew'], capture_output=True).returncode == 0:
            argv = [cand, '-X', 'utf8', os.path.abspath(__file__)] + sys.argv[1:]
            sys.exit(subprocess.run(argv).returncode)
    print("NOT RUN: no python with pcbnew found (exit 2, not a pass)")
    sys.exit(2)


def check(name, cond, detail=''):
    print(f"  {'ok  ' if cond else 'FAIL'}  {name}" + (f"  -- {detail}" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def _texts(board):
    """{uuid: (layer FILE token, knockout)} of the board-level texts and of
    those of the part the test adds."""
    from kicad_parser import pcbnew_layer_maps
    get_layer_name = pcbnew_layer_maps(board)[2]
    out = {}
    for d in board.GetDrawings():
        if d.GetClass() in ('PCB_TEXT', 'PCB_TEXTBOX'):
            out[d.m_Uuid.AsString()] = (get_layer_name(d.GetLayer()),
                                        bool(d.IsKnockout()))
    ours = {_uuid(k) for k in (*PART, '11')}
    for fp in board.GetFootprints():
        for d in (*fp.GetFields(), *fp.GraphicalItems()):
            if d.m_Uuid.AsString() in ours:
                out[d.m_Uuid.AsString()] = (get_layer_name(d.GetLayer()), bool(d.IsKnockout()))
    return out


def _apply_arm(p_in, tab, box):
    """Load `p_in` in a headless RoutingDialog, set the Move copper text box
    to `box`, run `tab`'s real apply with nothing to add, and return the
    board's texts."""
    import pcbnew
    from kicad_parser import build_pcb_data_from_board
    from kicad_routing_plugin import swig_gui
    board = pcbnew.LoadBoard(p_in)
    pcbnew.GetBoard = lambda: board
    dialog = swig_gui.RoutingDialog(None, build_pcb_data_from_board(board), p_in)
    # Run the dialog's deferred init now, while it exists: the Differential
    # and Fanout applies process events, which would otherwise run it after
    # an earlier arm's dialog is destroyed.
    import wx
    wx.GetApp().ProcessPendingEvents()
    try:
        dialog.move_text_check.SetValue(box)
        if tab == 'route':
            dialog._apply_results_to_board_body({}, 0, 0, 0.0,
                                                dialog._build_routing_config([], []))
        elif tab == 'planes':
            planes = dialog.planes_tab
            # What _run_create_planes stores for its apply.
            planes._plane_drc_config = dict(planes._build_mode_config())
            planes._apply_results_to_board_body()
        elif tab == 'diff':
            diff = dialog.differential_tab
            # What _on_route reads from the routing config for its apply.
            diff._move_copper_text = diff.get_routing_config().get(
                'move_copper_text', True)
            diff._apply_results_to_board({})
        else:
            # The fanout apply reads the box through its shared params.
            dialog.fanout_tab._apply_fanout_results([], [])
        return _texts(board)
    finally:
        dialog.Destroy()


def main():
    try:
        import pcbnew  # noqa: F401
        import wx  # noqa: F401
    except ImportError:
        _reexec()
    import pcbnew
    import wx
    sys.path.insert(0, REPO)
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    from kicad_writer import move_copper_text_to_silkscreen
    from kicad_routing_plugin import swig_gui
    from kicad_routing_plugin.gui_utils import move_copper_graphics_to_silkscreen_board

    src = open(BOARD, encoding='utf-8').read()
    # A renamed inner layer: the GUI must read the CANONICAL name.
    renamed = src.replace('(4 "In1.Cu" signal)', '(4 "In1.Cu" signal "Sig_Top")', 1)
    check('fixture: In1.Cu renamed', renamed != src)
    k = renamed.rindex('\t(embedded_fonts')
    blocks = ''.join('\t' + b.format(u=_uuid(key)) + '\n'
                     for key, (b, _l, _k) in BOARD_TEXTS.items())
    blocks += ('\t(footprint "t:text" (layer "F.Cu") (uuid "' + _uuid('12') + '") (at 20 20) (attr smd)\n'
               + ''.join('\t\t' + b.format(u=_uuid(key)) + '\n' for key, (b, _l, _k) in PART.items())
               + '\t\t' + HIDDEN.format(u=_uuid('11')) + ')\n')
    text_in = renamed[:k] + blocks + renamed[k:]

    with tempfile.TemporaryDirectory() as td:
        p_in = os.path.join(td, 'in.kicad_pcb')
        p_cli = os.path.join(td, 'cli.kicad_pcb')
        p_gui = os.path.join(td, 'gui.kicad_pcb')
        with open(p_in, 'w', encoding='utf-8') as fh:
            fh.write(text_in)
        with open(p_cli, 'w', encoding='utf-8') as fh:
            fh.write(move_copper_text_to_silkscreen(text_in))

        before = _texts(pcbnew.LoadBoard(p_in))
        check('input: every text loaded', len(before) == len(TEXTS) + 1, repr(before))
        for key, (_b, _l, ko) in TEXTS.items():
            got = before.get(_uuid(key))
            check(f'input {key}: on copper, knockout={ko}',
                  got is not None and got[0].endswith('.Cu') and got[1] == ko,
                  repr(got))

        cli = _texts(pcbnew.LoadBoard(p_cli))

        board = pcbnew.LoadBoard(p_in)
        # The apply path's order: the text mover, then the graphics mover.
        moved = swig_gui.RoutingDialog._move_copper_text_to_silkscreen(None, board)
        move_copper_graphics_to_silkscreen_board(board)
        gui = _texts(board)
        check(f'GUI mover reports {len(TEXTS)} moved', moved == len(TEXTS), repr(moved))

        pcbnew.SaveBoard(p_gui, board)
        saved = _texts(pcbnew.LoadBoard(p_gui))

        app = wx.App(False)  # noqa: F841 - must outlive the dialogs
        wx.Log.SetActiveTarget(wx.LogStderr())
        wx.MessageBox = lambda *a, **k: wx.OK
        applied = {(tab, box): _apply_arm(p_in, tab, box)
                   for tab in ('route', 'planes', 'diff', 'fanout')
                   for box in (True, False)}

    for key, (_b, want_layer, want_ko) in TEXTS.items():
        u = _uuid(key)
        want = (want_layer, want_ko)
        check(f'{key}: CLI output {want}', cli.get(u) == want, repr(cli.get(u)))
        check(f'{key}: GUI board {want}', gui.get(u) == want, repr(gui.get(u)))
        check(f'{key}: GUI board saved and reloaded {want}', saved.get(u) == want,
              repr(saved.get(u)))
    check('CLI and GUI agree on every text', cli == gui, f'cli={cli} gui={gui}')
    for (tab, box), got in applied.items():
        want = cli if box else before
        check(f'{tab} tab apply, Move copper text {"on" if box else "off"}: '
              f'texts {"as the CLI writer" if box else "where they were"}',
              got == want, f'got={got} want={want}')
    for name, got in (('CLI', cli), ('GUI', gui)):
        on_cu = sorted(u for u, (lay, _k) in got.items() if lay.endswith('.Cu'))
        check(f'{name}: no text left on copper but the hidden one', on_cu == [_uuid('11')], repr(on_cu))

    if FAILS:
        print(f"\nFAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    print("\nPASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
