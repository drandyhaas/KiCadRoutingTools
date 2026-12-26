#!/usr/bin/env python3
"""The finishing step (route.py --rails-only) through the GUI as through route.py.

The board: a power rail on an inner layer beside the mouth of a bay in the ground pour, with a ground via in the bay. At
its full width the rail would close the mouth and take the via off its pour, so it is drawn narrower there
(pour_guard.PourSplitCheck), and wide elsewhere. What it asks is the pour's fill: KiCad's refill of the written file on
the command line, the live board's in the GUI -- one board, so one fill. Neither leg is given a width: both read the
one the board's records hold.

The GUI leg is a plan of one step, `rails_only`, through the REAL headless dialog and plan executor
(`py_router/run_plan.py`). Both boards must hold the same tracks at the same widths, narrow at the mouth and wide away
from it, and every other net's copper as it was.

ipc-migration: the live board is the stand-in of fake_ipc_board.py over a copy of the input (a REAL KiCad in the
api-server lane), and the reader compared with the text parse is the kipy builder, over the real kipy items the stand-in
hands out.

Needs a python with wx + kipy: launched under any other, it re-execs into one
(`headless_plan.reexec_into_kicad`), and exits 77 only when there is none.

    python3 tests/gui_parity/test_rails_only_gui.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests'), HERE]
THIN, WANT = 0.1, 0.3
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(argv, what):
    r = subprocess.run(argv, capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO,
                       timeout=1800)
    text = (r.stdout or '') + (r.stderr or '')
    if r.returncode != 0 or 'Traceback' in text:
        raise AssertionError(f"BROKEN TEST: {what} did not run (exit {r.returncode})\n{text[-1500:]}")
    return text


def board(path):
    from synth import RoutingBoard
    b = RoutingBoard(layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    for ref, x in (('J1', 5), ('U3', 25)):
        b.pad(ref, x, 10, 'RAIL')
        b.via(x, 10, 'RAIL')
    b.seg(5, 10, 25, 10, 'RAIL', w=THIN, layer='In1.Cu')
    b.pad('U1', 10, 11.5, 'GND')
    b.pad('U2', 28, 13, 'GND')
    for x, y in ((10, 11.5), (28, 13)):
        b.via(x, y, 'GND')
    b.seg(8, 13, 13, 13, 'WALL', w=THIN, layer='In1.Cu')
    b.seg(13, 13, 13, 10.55, 'WALL', w=THIN, layer='In1.Cu')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "11111111-0000-4000-8000-000000000001") '
                   '(hatch edge 0.5)\n    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 9.4 9.9) (xy 30 9.9) (xy 30 20) (xy 9.4 20))))' % b.net('GND'))
    # (KiCad's own layer numbers: it opens this board)
    text = re.sub(r'\(layers \(0 "F.Cu".*?\)\)\n', '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) '
                  '(2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n', b.text(), count=1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2}}},
            'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1,
                                          'via_diameter': 0.5, 'via_drill': 0.3}]},
            'kicad_routing_tools': {'power_widths': {'RAIL': WANT}}}, f)


def tracks(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return sorted((pcb.nets[s.net_id].name, s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)),
                                                              (round(s.end_x, 3), round(s.end_y, 3)))),
                   round(s.width, 4)) for s in pcb.segments)


def live_read(path):
    """The board at PATH as the kipy builder reads it: off the server where a real KiCad has it open, else off the
    stand-in's items, which are real kipy ones (its own read is the text parse, which would grade itself here)"""
    import fake_ipc_board
    import kicad_parser as kp
    import kipy_hand_board as hand
    board_ = fake_ipc_board.install(path)
    if not isinstance(board_, fake_ipc_board.FakeIpcBoard):
        return kp.build_pcb_data_from_board(board_)
    by_hand = hand.HandBoard([n.name for n in board_.pcb_data.nets.values() if n.name])
    by_hand.tracks, by_hand.vias = board_.get_tracks(), board_.get_vias()
    return hand.build(by_hand, path)


def main():
    try:
        import kipy    # noqa: F401
        import wx      # noqa: F401
    except Exception as e:                                     # noqa: BLE001
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f"SKIP: needs a python with wx + kipy, and none was found: {e}")
        return 77
    py = [sys.executable, '-X', 'utf8']
    with tempfile.TemporaryDirectory() as td:
        src, cli, gui, plan = (os.path.join(td, n) for n in ('in.kicad_pcb', 'cli.kicad_pcb', 'gui.kicad_pcb', 'p.json'))
        board(src)
        said = run(py + [os.path.join(REPO, 'py_router', 'route.py'), src, cli, '--rails-only'], 'route.py')
        with open(plan, 'w', encoding='utf-8') as f:
            json.dump({'steps': [{'action': 'route', 'params': {'rails_only': True}, 'nets': ['*']}]}, f)
        run(py + [os.path.join(REPO, 'py_router', 'run_plan.py'), src, plan, '-o', gui, '--timeout', '1500'],
            'run_plan.py')
        was, c, g = tracks(src), tracks(cli), tracks(gui)
        print("one rail beside the mouth of a bay in the ground pour, CLI vs the real dialog")
        rail = [t for t in c if t[0] == 'RAIL']
        mouth = [t[4] for t in rail if t[2][0] <= 13.0 <= t[3][0]]
        away = [t[4] for t in rail if t[2][0] == 5.0 or t[3][0] == 25.0]
        ok(mouth and max(mouth) < WANT and 'held narrower' in said, f"the CLI: {mouth} mm at the mouth")
        ok(away and min(away) == WANT, f"and {away} mm away from it")
        ok(c == g, f"the GUI draws the same: {g}")
        ok([t for t in c if t[0] != 'RAIL'] == [t for t in was if t[0] != 'RAIL'], "no other net's copper is touched")

        print("an arc, a track with exposed copper, a grouped one and a plain one, each beside a tight spot")
        import test_rail_width_items as kinds
        from kicad_parser import parse_kicad_pcb
        kinds.write_board(src, tight=True)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            text, live = parse_kicad_pcb(src), live_read(src)
        read = [sorted((p.nets[s.net_id].name, bool(s.arc), s.mask_exposed, s.mask_margin) for s in p.segments)
                for p in (text, live)]
        ok(read[0] == read[1] and any(r[1] for r in read[0]) and any(r[2] for r in read[0]),
           "both parse paths name the arc's chords and the exposed copper alike")
        run(py + [os.path.join(REPO, 'py_router', 'route.py'), src, cli, '--rails-only'], 'route.py')
        run(py + [os.path.join(REPO, 'py_router', 'run_plan.py'), src, plan, '-o', gui, '--timeout', '1500'],
            'run_plan.py')
        ours = [t for t in kinds.items(src) if t[-1].startswith(kinds.UID)]
        # (a piece laid anew has a uuid of its own on each front, and KiCad renames what is no uuid)
        def named(path):
            return sorted(((*t[:-1], t[-1] if t[-1].startswith(kinds.UID) else '') for t in kinds.items(path)), key=str)
        c, g = named(cli), named(gui)
        ok(c == g and len(c) > len(ours), "the GUI ships what the CLI ships, item by item")
        if c != g:
            print('    CLI', [t for t in c if t not in g], '\n    GUI', [t for t in g if t not in c])
        still = {t[-1]: t for t in g}
        ok(all(t[-1] in still and still[t[-1]][1:4] == t[1:4] and still[t[-1]][5:7] == t[5:7] for t in ours
               if t[0] != 'GROUPED') and [t[1] for t in g if t[0] == 'ARC'].count('arc') == 1,
           "the arc is the arc and the exposed track is exposed")
        ok(set(kinds.members(gui)) == set(kinds.members(cli)) == {kinds.UID + 'a', kinds.UID + 'b'},
           f"the group holds what it held: {kinds.members(gui)}")

        # The Autorouter tab brings a chain's result onto the open board: an item whose width alone changed stays there
        import fake_ipc_board
        from kicad_routing_plugin.result_apply import apply_poses_and_copper, copper_plan
        kinds.write_board(src, tight=True)
        put = os.path.join(td, 'put.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            board_ = fake_ipc_board.install(src)
            result = parse_kicad_pcb(cli)
            apply_poses_and_copper(board_, result, [], copper=copper_plan(board_, result))
        board_.save_as(put, overwrite=True, include_project=True)
        ok(named(put) == c and set(kinds.members(put)) == set(kinds.members(cli)),
           "and so does Apply Result, which brings the same board onto the open one")
        if named(put) != c:
            print('    result', [t for t in c if t not in named(put)], '\n    applied', [t for t in named(put) if t not in c])
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
