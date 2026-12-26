#!/usr/bin/env python3
"""replay_round.py WORK OUT_DIR --sizes CLR,TRK,FTRK,VIA,DRILL --k K --ends-from ROUND_DIR -- a bus's whole route run
again from its recorded work dir: whole_route.chain under the settings route_bus gives it (STEP_SETTINGS, the run's rules
at its sizes, the bus's ROUTE_LAYERS), in process as --inproc runs it, on the ENDS of the recorded round (its fo.kicad_pcb
with siblings, fo.plan.json and fo.log copied in where bus_ends.py would write them), so the solve, the loop and the lay
run on the very same ends; with `--solve-from` its first SOLVE is the recorded round's too (solve.json and its log), so the
loop runs on the very same plan.

What it is for: a change to the solve, the loop or the lay judged on the ends a recorded run laid. WORK is the bus's work
dir (route_bus's BUS.bus: frame.kicad_pcb). Its lines to stdout, its run dir OUT_DIR/run; the last line the chain's
grade."""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # a research tool (awx), catalogued, shown at no door

import argparse
import contextlib
import io
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('work', help="the bus's work dir (route_bus's BUS.bus: frame.kicad_pcb)")
    ap.add_argument('out_dir')
    ap.add_argument('--sizes', required=True, metavar='CLR,TRK,FTRK,VIA,DRILL[,H2H[,EDGE]]',
                    help="the run's --clearance-ceiling, --track-width, --fanout-track-width, --via-size, --via-drill, and "
                         "its --hole-to-hole-clearance and --board-edge-clearance where it gave them (else the board's)")
    ap.add_argument('--k', type=int, required=True, help="the bus's width (route_bus's K)")
    ap.add_argument('--dest', default=None, help='the destination part(s) (default: DEST, else U1)')
    ap.add_argument('--layers', default=None, help="the bus's routing layers (default F.Cu,B.Cu and the inner ones)")
    ap.add_argument('--ends-from', required=True, metavar='ROUND_DIR', help='the recorded round whose ends to take')
    ap.add_argument('--solve-from', default=None, metavar='ROUND_DIR',
                    help='a recorded round whose first solve to take (that round\'s ends with it)')
    ap.add_argument('--set', action='append', default=[], metavar='K=V', help='a setting for the round')
    a = ap.parse_args()
    work, out = os.path.abspath(a.work), os.path.abspath(a.out_dir)
    ends_from = os.path.abspath(a.ends_from)
    so_from = os.path.abspath(a.solve_from) if a.solve_from else None
    os.chdir(HERE)
    import route_bus as rb
    import rules as _rules
    import whole_route as wr
    from kicad_parser import parse_kicad_pcb
    frame = os.path.join(work, 'frame.kicad_pcb')
    clr, trk, ftrk, vs, vd, h2h, edge = (list(float(x) for x in a.sizes.split(',')) + [None, None])[:7]
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        rr = rb.resolve_rules(frame, clearance_ceiling=clr, track_width=trk, fanout_track_width=ftrk, via_size=vs,
                              via_drill=vd, hole_to_hole_clearance=h2h,
                              board_edge_clearance=edge, log=lambda *x: None)
        cu = parse_kicad_pcb(frame).board_info.copper_layers
    layers = a.layers or ','.join(['F.Cu', 'B.Cu'] + [L for L in cu if L not in ('F.Cu', 'B.Cu')])
    settings = {'ROUTE_LAYERS': layers, **rb.STEP_SETTINGS, _rules.SETTING: _rules.as_setting(rr)}
    settings.update(kv.partition('=')[::2] for kv in a.set)
    os.makedirs(out, exist_ok=True)
    wr.INPROC = True
    run0 = wr.run

    def run_(argv, env, *x, **k):
        # (the ends taken from the recorded round)
        if argv and argv[0] == 'bus_ends.py':
            d_ = os.path.dirname(argv[1])
            for f_ in ('fo.kicad_pcb', 'fo.kicad_pro', 'fo.kicad_prl', 'fo.plan.json', 'fo.log'):
                if os.path.isfile(os.path.join(ends_from, f_)):
                    shutil.copy2(os.path.join(ends_from, f_), os.path.join(d_, f_))
            print(f'replay_round: the ends taken from {ends_from}', flush=True)
            return 0, ''
        return run0(argv, env, *x, **k)
    wr.run = run_
    if so_from:
        run1 = wr.run
        taken = []

        def run_s(argv, env, *x, **k):
            # (the round's FIRST solve -- its solve.json beside its solve.log, never a loop's re-solve -- taken from the
            # recorded round)
            lp_ = k.get('log_path') or ''
            if (argv and argv[0] == 'whole_solve.py' and not taken and os.path.basename(argv[1]) == 'solve.json'
                    and os.path.basename(lp_) == 'solve.log'):
                taken.append(argv[1])
                for f_ in ('solve.json', 'solve.crowded.json'):
                    if os.path.isfile(os.path.join(so_from, f_)):
                        shutil.copy2(os.path.join(so_from, f_), os.path.join(os.path.dirname(argv[1]), f_))
                if os.path.isfile(os.path.join(so_from, 'solve.log')):
                    shutil.copy2(os.path.join(so_from, 'solve.log'), lp_)
                print(f'replay_round: the first solve taken from {so_from}', flush=True)
                return 0, ''
            return run1(argv, env, *x, **k)
        wr.run = run_s
    with rb.step_policy(rr, settings):
        rc, grade = wr.chain(a.k, os.path.join(out, 'run'), frame, a.dest or os.environ.get('DEST') or 'U1', settings=settings)
    print(f'replay_round: chain exit {rc}; {grade}')
    sys.exit(rc)


if __name__ == '__main__':
    main()
