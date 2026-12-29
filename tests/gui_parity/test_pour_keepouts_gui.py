#!/usr/bin/env python3
"""The Planes tab adds the pour keep-outs the command line adds.

A plane step draws a rule area that bars the pour round each milled NPTH slot
(#448) and round a printed antenna, and lets tracks, vias and pads in. The tab
asked for it by KiCad 9's name of the switch, SetDoNotAllowCopperPour, which
KiCad 10 calls SetDoNotAllowZoneFills: on every KiCad 10 the call failed, the
console said "Failed to add NPTH-slot keepout ...", and the pour ran up to the
slot and over the antenna.

  1. Create + apply on a board with an NPTH slot, against route_planes.py on
     the same file: the same rule areas (name, layers, corners, what each lets
     in), on a board saved and read back.
  2. gui_utils.bar_the_pour on a zone with either name of the switch alone.
  3. Create + apply on a board with an isolation barrier (tests/test_pours_stay_on_their_side.py's), against the command line on the same file: a
     plane is cut to its own side, to the same corners.

Needs KiCad python (wx + pcbnew); re-execs into it like its siblings, and
does not self-skip.

    python3 tests/gui_parity/test_pour_keepouts_gui.py
"""
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'py_router'), REPO):
    sys.path.insert(0, _p)

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail else ''))
    if not ok:
        FAILS.append(name)


BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "GND")
  (footprint "t:TH" (layer "F.Cu") (at 6 6)
    (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8)
      (layers "*.Cu") (net 1 "GND")))
  (footprint "t:SW" (layer "F.Cu") (at 13 13)
    (property "Reference" "SW1" (at 0 0) (layer "F.SilkS"))
    (pad "" np_thru_hole oval (at 0 0) (size 3 1) (drill oval 3 1)
      (layers "*.Cu" "*.Mask")))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default))
    (fill none) (layer "Edge.Cuts"))
)
'''


def rule_areas(path):
    """The board file's rule areas: {name: (layers, corners, what it lets in)}."""
    from kicad_parser import parse_kicad_pcb
    return {k['name']: (tuple(sorted(k['layers'])),
                        frozenset((round(x, 3), round(y, 3)) for x, y in k['polygon']),
                        tuple(sorted((w, bool(v)) for w, v in k.items() if w.endswith('_allowed'))))
            for k in parse_kicad_pcb(path).board_info.keepouts}


def pours(path):
    """The board file's pours: [(net, layer, corners, the corners of its cut-outs)]."""
    from kicad_parser import parse_kicad_pcb
    ring = lambda r: frozenset((round(x, 3), round(y, 3)) for x, y in r)          # noqa: E731
    return sorted((z.net_name, z.layer, sorted(ring(z.polygon)), sorted(sorted(ring(h)) for h in z.holes or ())) for z in parse_kicad_pcb(path).zones)


def from_the_tab(path, saved, read=None, layers=('F.Cu', 'B.Cu')):
    import pcbnew
    from kicad_parser import build_pcb_data_from_board
    from kicad_routing_plugin import swig_gui
    from tool_records import save_board
    board = pcbnew.LoadBoard(path)
    pcbnew.GetBoard = lambda: board
    dialog = swig_gui.RoutingDialog(None, build_pcb_data_from_board(board), path)
    tab = dialog.planes_tab
    try:
        tab._run_create_planes({'assignments': [(['GND'], list(layers))], 'via_size': 0.6, 'via_drill': 0.3,
                                'clearance': 0.2, 'track_width': 0.2, 'grid_step': 0.1, 'add_gnd_vias': False})
        tab._apply_results_to_board_body()
    finally:
        dialog.Destroy()
    save_board(pcbnew.SaveBoard, saved, board)
    return (read or rule_areas)(saved)


def from_the_command_line(path, out, read=None, layers=('F.Cu', 'B.Cu')):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route_planes.py'), path, out,
                        '--nets', *['GND'] * len(layers), '--plane-layers', *layers, '--clearance', '0.2'],
                       capture_output=True, text=True, cwd=REPO)
    if r.returncode != 0 or not os.path.isfile(out):
        print(r.stdout[-1500:] + r.stderr[-1500:])
        return {}
    return (read or rule_areas)(out)


class _Zone:
    """A zone whose bindings have one name of the pour's switch."""

    def __init__(self, switch):
        self.said = {}
        setattr(self, switch, lambda on: self.said.__setitem__('pour', on))
        for n in ('Tracks', 'Vias', 'Pads', 'Footprints'):
            setattr(self, 'SetDoNotAllow' + n, lambda on, n=n: self.said.__setitem__(n, on))

    def SetIsRuleArea(self, on):
        self.said['rule area'] = on


def main():
    try:
        import wx
        import pcbnew
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad()
        print("ERROR: no python with pcbnew + wx found; this gate does not self-skip")
        return 2
    app = wx.App(False)          # noqa: F841 - must outlive the dialogs
    wx.Log.SetActiveTarget(wx.LogStderr())
    wx.MessageBox = lambda *a, **k: wx.OK
    print(f"KiCad {pcbnew.GetBuildVersion()}")

    d = tempfile.mkdtemp(prefix='pourkeepouts_')
    try:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(BOARD)
        print("--- a board with a milled slot")
        cli = from_the_command_line(path, os.path.join(d, 'cli.kicad_pcb'))
        check("route_planes draws one keep-out, round the slot, on both layers",
              [(n, k[0]) for n, k in cli.items()] == [('npth-slot-keepout-SW1-0', ('B.Cu', 'F.Cu'))], str(list(cli)))
        check("it bars the pour and nothing else",
              [[w for w, let_in in k[2] if not let_in] for k in cli.values()] == [['copper_pour_allowed']])
        gui = from_the_tab(path, os.path.join(d, 'gui.kicad_pcb'))
        check("the Planes tab draws the same one", gui == cli,
              ', '.join(f"{n} on {'+'.join(k[0])}, {len(k[1])} corners" for n, k in gui.items()) or 'none')
        print("--- a board with an isolation barrier")
        sys.path.insert(0, os.path.join(REPO, 'tests'))
        import test_pours_stay_on_their_side as sided
        path = sided.board(d, 'sides', sided.LEFT + sided.RIGHT + sided.BETWEEN + sided.RELAY)
        cli = from_the_command_line(path, os.path.join(d, 'sides_cli.kicad_pcb'), pours, ['B.Cu'])
        wide = max((x for _n, _l, ring, _h in cli for x, _y in ring), default=60)
        check("route_planes cuts the plane to its own side", [c[:2] for c in cli] == [('GND', 'B.Cu')] and wide < 40, f"{[c[:2] for c in cli]}, it reaches x = {wide:g} of 60")
        gui = from_the_tab(path, os.path.join(d, 'sides_gui.kicad_pcb'), pours, ['B.Cu'])
        check("the Planes tab to the same corners", gui == cli and bool(cli), f"{[(c[:2], len(c[2])) for c in gui]} against {[(c[:2], len(c[2])) for c in cli]}")
    finally:
        shutil.rmtree(d, ignore_errors=True)

    print("--- either name of the switch")
    from kicad_routing_plugin.gui_utils import bar_the_pour
    for switch in ('SetDoNotAllowZoneFills', 'SetDoNotAllowCopperPour'):
        z = _Zone(switch)
        bar_the_pour(z)
        check(f"{switch} alone", z.said == {'rule area': True, 'pour': True, 'Tracks': False, 'Vias': False,
                                            'Pads': False, 'Footprints': False}, str(z.said))

    print(f"FAILED: {', '.join(FAILS)}" if FAILS else "ALL PASS")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
