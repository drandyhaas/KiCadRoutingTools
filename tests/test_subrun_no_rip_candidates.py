#!/usr/bin/env python3
"""A route run with no reconcile of its own takes no pre-existing rip candidate unless its caller says so.

Main-pass rip candidacy registers a board's small unprotected pre-existing nets as nets the run may take up, with
custody: a victim it cannot route again is caught by the run's final reconciliation. A run with final_reconcile=False
has none -- route.py's own reconcile sub-run, and the plane repair's sub-runs (a supply pad's via that took up a net
reconnects that net at once; the end-of-run reconnect; a region join's strap). One of them, reconnecting the net a
tap had taken up, took up a THIRD net's escape and left it a stub: the tap stood, counted as "1 net it ripped routed
again", and the third net shipped open. So batch_route's default for `rip_preexisting` follows `final_reconcile`.

Checks, on test_734's board (six two-pad nets, each with an open stub -- the candidacy trigger), routing one net:
1. a top-level run registers candidates (the gate is exercised, not vacuous);
2. a run with final_reconcile=False registers none;
3. ...unless its caller passes rip_preexisting=True.

    python3 tests/test_subrun_no_rip_candidates.py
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
MARK = 'registered as main-pass rip candidates'


def check(name, cond):
    print(("  ok   " if cond else "  FAIL ") + name)
    if not cond:
        FAILS.append(name)


def _run(src, td, tag, **kw):
    import route
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        route.batch_route(src, os.path.join(td, f'{tag}.kicad_pcb'), ['N1'], layers=['F.Cu', 'B.Cu'],
                          track_width=0.15, clearance=0.15, grid_step=0.1, **kw)
    return buf.getvalue()


def main():
    from test_734_reconcile_scope import _board_text
    os.environ.pop('KICAD_RIP_PREEXISTING', None)
    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, 'in.kicad_pcb')
        with open(src, 'w') as f:
            f.write(_board_text())
        check("a top-level run registers pre-existing rip candidates", MARK in _run(src, td, 'top'))
        check("a run with no reconcile of its own registers none",
              MARK not in _run(src, td, 'sub', final_reconcile=False))
        check("...unless its caller asks for them",
              MARK in _run(src, td, 'asked', final_reconcile=False, rip_preexisting=True))
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: a run without a reconcile takes no pre-existing rip candidate")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
