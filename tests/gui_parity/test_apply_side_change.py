#!/usr/bin/env python3
"""A result with parts on the board's other side, brought onto the open board: every pad lands where pcbnew's own flip puts it.

"Apply" (the Placement, Autorouter and Bus tabs, result_apply) gives a live part the result's side, place and angle. Over IPC a
part's side is KiCad's to change (Board.flip_items): with the footprint's `layer` set instead, KiCad 11 called it a back-side
part and left its pads, paste and drawings on the front, not mirrored; and the part KiCad hands back is the one to place, for
the one handed in keeps its old pads.

The wanted board is pcbnew's: some parts moved, turned and flipped (FOOTPRINT.Flip), one only moved, one only turned. After the
apply, read back from the live board:
1. every part is where the result has it, on its side, and no part's lock changed;
2. every pad of the board has the result's place, layers, size and net;
3. the parts not named are not touched;
4. the user is told of two undo steps: the sides, then the rest (one for both, and KiCad 11's Undo left the sides changed);
5. when KiCad takes the sides and not the rest, the parts are back on their own.
(Texts are not graded: KiCad 11.0.0-rc1 loses the angle of a part's texts when the part is sent over the API.)

Needs pcbnew for the wanted board, wx and kipy for the plugin; re-execs into such a python, exits 77 with a SKIP: reason when
there is none. The live board is the stand-in of fake_ipc_board.py, a REAL KiCad 11 in the api-server lane.

    python3 tests/gui_parity/test_apply_side_change.py
"""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), HERE]
#: board: the parts flipped, moved and turned (an array, a connector, a gull-wing part, two-pad parts), one moved, one turned
CASES = {'glasgow_revC': (['U30', 'J5', 'C12'], 'C13', 'C14'), 'splitflap_driver': (['U2', 'R1', 'C2'], 'C3', 'R2')}
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def _reexec():
    from kicad_locate import kicad_python_candidates
    for cand in kicad_python_candidates():
        if cand != sys.executable and os.path.exists(cand) and subprocess.run(
                [cand, '-c', 'import pcbnew, wx, kipy'], capture_output=True).returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print("SKIP: no python with pcbnew + wx + kipy found (KiCad 9 or 10's, with kicad-python)")
    sys.exit(77)


def wanted(src, dst, flipped, moved, turned):
    import pcbnew
    b = pcbnew.LoadBoard(src)
    for i, ref in enumerate(flipped):
        fp = b.FindFootprintByReference(ref)
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
        fp.SetPosition(fp.GetPosition() + pcbnew.VECTOR2I(1_000_000 * (i + 1), 500_000))
        fp.SetOrientationDegrees(fp.GetOrientationDegrees() + (90, 180, 45)[i])
    fp = b.FindFootprintByReference(moved)
    fp.SetPosition(fp.GetPosition() + pcbnew.VECTOR2I(700_000, -300_000))
    fp = b.FindFootprintByReference(turned)
    fp.SetOrientationDegrees(fp.GetOrientationDegrees() - 90)
    pcbnew.SaveBoard(dst, b, True)


def read(path):
    """({part: (its side, its lock, x, y, angle)}, {part: [(number, net, layers, x, y, width, height, angle) of each pad]})"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return ({r: (f.layer, f.locked, f.x, f.y, f.rotation % 360) for r, f in pcb.footprints.items()},
            {r: sorted((p.pad_number, p.net_name, ' '.join(sorted(p.layers)), p.global_x, p.global_y, p.size_x, p.size_y,
                        p.rect_rotation % 90) for p in f.pads) for r, f in pcb.footprints.items()})


def alike(a, b):
    """equal, numbers to 10 nm: a part turned by 45 degrees is rounded once by each side"""
    if isinstance(a, float) and isinstance(b, float):
        return abs(a - b) <= 1e-5
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)):
        return len(a) == len(b) and all(map(alike, a, b))
    return a == b


def main():
    try:
        import kipy                                             # noqa: F401
        import pcbnew                                           # noqa: F401
        import wx                                               # noqa: F401
    except ImportError:
        _reexec()
    import fake_ipc_board
    import kicad_ipc_adapter as A
    from kicad_parser import parse_kicad_pcb
    from kicad_routing_plugin.result_apply import apply_poses_and_copper, pose_moves
    tmp = tempfile.mkdtemp(prefix='krt_side_')
    for name, (flipped, moved, turned) in CASES.items():
        print(name)
        src, want, live, got = (os.path.join(tmp, f'{name}_{n}.kicad_pcb') for n in ('src', 'want', 'live', 'got'))
        shutil.copy(os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb'), src)
        shutil.copy(src, live)
        wanted(src, want, flipped, moved, turned)
        board = fake_ipc_board.install(live)
        with contextlib.redirect_stdout(io.StringIO()):
            result = parse_kicad_pcb(want)
            moves, _outline, unreachable = pose_moves(board, result)
        if sorted(m[0] for m in moves) != sorted([*flipped, moved, turned]) or unreachable:
            raise AssertionError(f'BROKEN TEST: the moves are {sorted(m[0] for m in moves)}, {unreachable}')
        since = A.undo_steps()
        apply_poses_and_copper(board, result, moves)
        hint = A.undo_hint(since)
        board.save_as(got, overwrite=True, include_project=False)
        w, g, was = read(want), read(got), read(src)
        off = {r: (g[0].get(r), v) for r, v in w[0].items() if not alike(g[0].get(r), v)}
        check('1. every part is where the result has it, on its side', not off, dict(list(off.items())[:3]))
        off = {r: (g[1].get(r, [])[:1], v[:1]) for r, v in w[1].items() if not alike(g[1].get(r), v)}
        check(f'2. every one of its {sum(map(len, w[1].values()))} pads too', not off and len(g[1]) == len(w[1]), f'not those of {off}')
        rest = [r for r in was[1] if r not in (*flipped, moved, turned)]
        check('3. the other parts are untouched', all(alike(was[1][k], g[1].get(k)) for k in rest))
        backs = [r for r in flipped if was[0][r][0] != g[0][r][0]]
        check('   (and the flipped ones did change side)', backs == flipped, backs)
        check('4. two undo steps are told of', hint == 'Edit -> Undo 2 times', hint)

        shutil.copy(src, live)
        board, push, raised = fake_ipc_board.install(live), A._Commit.push, None
        moves = pose_moves(board, result)[0]

        def only_sides(self, message):
            if message.endswith(')'):
                return push(self, message)
            raise ConnectionError('KiCad has closed the connection')
        A._Commit.push = only_sides
        try:
            apply_poses_and_copper(board, result, moves)
        except ConnectionError as e:
            raised = str(e)
        finally:
            A._Commit.push = push
        board.save_as(got + '.back.kicad_pcb', overwrite=True, include_project=False)
        g = read(got + '.back.kicad_pcb')
        off = {r: g[0].get(r) for r, v in was[0].items() if not alike(g[0].get(r), v)}
        off.update({r: g[1].get(r, [])[:1] for r, v in was[1].items() if not alike(g[1].get(r), v)})
        check('5. not taken: it raises, and every part is as it was', raised and not off, (raised, dict(list(off.items())[:2])))
    shutil.rmtree(tmp, ignore_errors=True)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'PASS: a part on the other side')
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)                                  # (wx may crash as the interpreter tears it down)


if __name__ == '__main__':
    main()
