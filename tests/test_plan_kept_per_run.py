#!/usr/bin/env python3
"""A route run starts with none of an earlier run's plan-kept nets.

plan_together.KEPT names the nets a run's plan (KICAD_PLAN_TOGETHER) routed, so that no lap of the same run rips one:
batch_route drops them from its rip candidates. It is process-wide because the run's laps need it -- each lap is a
nested batch_route in the same process. A CLI step is a process of its own, so there KEPT starts empty. The GUI runs
every step in KiCad's one process, handing batch_route its PCBData; there the names an earlier run's plan kept stayed
in KEPT, and every later run, with a plan or without one, took none of those nets as a rip candidate. So a top-level
run (final_reconcile) empties it as it starts, as it empties its run ledgers.

Checks, on test_734's board (six two-pad nets, each with an open stub: the pre-existing rip candidacy trigger),
routing N1 as the GUI does -- in this process, its PCBData handed in, the results returned:
1. control: with KEPT empty, the run's rip authority holds the five other nets (the check below is not vacuous);
2. with KEPT holding those five names, left by an earlier run, the run's rip authority holds them all the same;
3. ...and the earlier run's names are gone from KEPT once the run is over.

    python3 tests/test_plan_kept_per_run.py
"""
import contextlib
import io
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'py_router'))
sys.path.insert(0, HERE)

FAILS = []
OTHERS = ['N2', 'N3', 'N4', 'N5', 'N6']


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f" ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def _authority(src):
    """The names of the nets a GUI-style run of N1 on SRC took rip authority over."""
    import route
    from kicad_parser import parse_kicad_pcb
    pcb = parse_kicad_pcb(src)
    with contextlib.redirect_stdout(io.StringIO()):
        route.batch_route(src, '', ['N1'], pcb_data=pcb, return_results=True, layers=['F.Cu', 'B.Cu'],
                          track_width=0.15, clearance=0.15, grid_step=0.1)
    return {pcb.nets[n].name for n in (getattr(pcb, '_rip_authority_ids', None) or ()) if n in pcb.nets}


def main():
    from test_734_reconcile_scope import _board_text
    import plan_together
    os.environ.pop('KICAD_RIP_PREEXISTING', None)
    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, 'in.kicad_pcb')
        with open(src, 'w') as f:
            f.write(_board_text())
        plan_together.KEPT.clear()
        clean = _authority(src)
        check("control: a run takes rip authority over the board's other open nets",
              set(OTHERS) <= clean, f"authority over {sorted(clean)}")
        plan_together.KEPT.update(OTHERS)       # an earlier run's plan kept these
        stale = _authority(src)
        check("an earlier run's plan-kept nets are rip candidates of the next run all the same",
              set(OTHERS) <= stale, f"authority over {sorted(stale)}")
        check("...and the earlier run's names are gone from KEPT once it is over",
              not (set(OTHERS) & plan_together.KEPT), f"KEPT {sorted(plan_together.KEPT)}")
        plan_together.KEPT.clear()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: a route run starts with none of an earlier run's plan-kept nets")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
