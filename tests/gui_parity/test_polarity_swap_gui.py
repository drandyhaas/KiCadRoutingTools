#!/usr/bin/env python3
"""A pair whose two ends are of opposite hands, routed with polarity swaps allowed: the window swaps the pads as the CLI does.

The route lays P onto the pad that is N's until the swap, and N onto P's; then the two pads' nets are exchanged. The file writer
does it in the file. Over IPC the pads go back to KiCad, and KiCad 11 takes a pad only with its footprint named as the
container: sent like a track it was refused, item by item, in an answer nobody read -- the tracks were there and the pads had
their old nets, a short at each end.

The board of tests/test_1830_swap_route_post_swap_nets.py (two connector pads of one pair exchanged), the pair step as a plan
through the REAL headless dialog, the same step with route_diff.py:
1. both swap the pair (the test would otherwise look at nothing);
2. the two pads carry each other's nets on the live board, as in the CLI's file, and no other pad's net changed;
3. the live board has the CLI's tracks and vias, to the nanometre, by net;
4. the pair is clean and connected on the live board.

ipc-migration only: the live board is the stand-in of fake_ipc_board.py over a copy of the input, a REAL KiCad 11 in the
api-server lane. Needs a python with wx + kipy; re-execs into one, exits 77 with a SKIP: reason when there is none.

    python3 tests/gui_parity/test_polarity_swap_gui.py
"""
import os
import subprocess
import sys
import tempfile
from collections import Counter

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests'), HERE]
NETS, FAILS = ['/IO_Banks/Z3_P', '/IO_Banks/Z3_N'], []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail else ''), flush=True)
    if not ok:
        FAILS.append(name)


def read(path):
    """({(part, pad, place in the part): net}, the tracks, the vias) of the board at PATH, in nanometres"""
    from kicad_parser import mm_to_iu as nm, parse_kicad_pcb
    pcb = parse_kicad_pcb(path)
    name = {i: n.name for i, n in pcb.nets.items()}
    ends = lambda s: tuple(sorted(((nm(s.start_x), nm(s.start_y)), (nm(s.end_x), nm(s.end_y)))))        # noqa: E731
    return ({(ref, p.pad_number, i): p.net_name for ref, f in pcb.footprints.items() for i, p in enumerate(f.pads)},
            Counter((ends(s), nm(s.width), s.layer, name.get(s.net_id)) for s in pcb.segments if not s.graphic),
            Counter((nm(v.x), nm(v.y), nm(v.size), nm(v.drill), name.get(v.net_id)) for v in pcb.vias))


def main():
    try:
        import kipy                                             # noqa: F401
        import wx                                               # noqa: F401
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print("SKIP: no python with wx + kipy found (this gate drives the plugin)")
        sys.exit(77)
    import test_1830_swap_route_post_swap_nets as T
    from copy_board import copy_board
    from headless_plan import run_plan
    tmp = tempfile.mkdtemp(prefix='krt_swap_')
    board = T.fixture(tmp)
    live, out = (os.path.join(tmp, n) for n in ('live.kicad_pcb', 'cli.kicad_pcb'))
    copy_board(board, live)
    tool = lambda name, *a: subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', name), *a],     # noqa: E731
                                           capture_output=True, text=True)
    r = tool('route_diff.py', board, out, '--nets', *NETS, '--no-bga-zones', '--polarity-swap-nets', '*')
    if r.returncode or not os.path.isfile(out):
        raise AssertionError(f"BROKEN TEST: route_diff.py failed ({r.returncode})\n{r.stdout[-1500:]}{r.stderr[-1500:]}")
    got = run_plan(live, [{'action': 'route_diff', 'pairs': NETS, 'params': {'polarity_swap_nets': ['*'], 'no_bga_zone': 'ALL'}}], timeout=1200)
    if got['aborted']:
        raise AssertionError(f"BROKEN TEST: the plan was not carried out: {got['aborted']}")
    before, cli, gui = read(board), read(out), read(live)
    changed = lambda b: {k: (before[0][k], n) for k, n in b[0].items() if n != before[0][k]}                               # noqa: E731
    want = {(T.REF, T.PAD_A), (T.REF, T.PAD_B)}
    check('1. the CLI swaps the pair at the exchanged end', {k[:2] for k in changed(cli)} == want, changed(cli))
    check('2. the live board has the same two pads swapped, and no other', changed(gui) == changed(cli) and gui[0] == cli[0], changed(gui))
    check('3. ...and the CLI\'s tracks', gui[1] == cli[1] and sum(cli[1].values()) > 0,
          f'{sum(gui[1].values())} and {sum(cli[1].values())}, {sum((gui[1] - cli[1]).values())} its alone')
    check('3. ...and its vias', gui[2] == cli[2], f'{sum(gui[2].values())} and {sum(cli[2].values())}')
    d, c = (tool(t, live, '--nets', *NETS).stdout for t in ('check_drc.py', 'check_connected.py'))
    check('4. the pair is clean there', 'NO DRC VIOLATIONS FOUND' in d, d[-300:] if 'NO DRC' not in d else '')
    check('4. ...and connected', 'ALL NETS FULLY CONNECTED' in c, c[-300:] if 'ALL NETS' not in c else '')
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'PASS: a polarity swap')
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)                                  # (wx may crash as the interpreter tears it down)


if __name__ == '__main__':
    main()
