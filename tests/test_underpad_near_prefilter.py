#!/usr/bin/env python3
"""The QFN under-pad escape's per-object loops test only the objects near
each candidate, and decide exactly what testing every object decided.

`via_clears` and `stub_clears_erased` run per CANDIDATE via site, and each
used to test the candidate against every via, drilled hole, pad and track on
the board, and every piece of copper on the fanned nets: on a 56-pin escape
down its clearance and via ladder that was 27M exact pad-to-stub tests, 755 of
850 profiled seconds. Each loop now runs its own test, in its own order, only
on the objects `qfn_fanout._near_indices` (and its box and track siblings)
keep -- those within the widest pair clearance the loop prices any of them at,
plus NEAR_SLACK -- so the first refusal, and what it names, is the one the
whole loop found.

On kicad_files/routed_output.kicad_pcb's QFN (a routed board: erased vias,
segments and pads on the fanned nets, foreign tracks and vias):
  1. the escape is IDENTICAL with the prefilters keeping every object --
     tracks, vias, dropped nets and what refused each dropped pad's sites;
  2. the exact pad-to-stub test runs at least 20x less often (measured
     2,235,458 -> 12,290);
  3. negative control: prefilters that keep NOTHING change the escape, so
     check 1 can see a wrong prefilter.

    python3 tests/test_underpad_near_prefilter.py
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                               # noqa: E402

import check_drc                                                 # noqa: E402
import qfn_fanout                                                # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def _keep_all():
    return {'_near_indices': lambda cx, *a: np.arange(len(cx)),
            '_boxes_near_segment': lambda bx0, *a: np.arange(len(bx0)),
            '_segment_point_distances': lambda ax0, *a: np.zeros(len(ax0))}


def _keep_none():
    return {'_near_indices': lambda cx, *a: np.arange(0),
            '_boxes_near_segment': lambda bx0, *a: np.arange(0),
            '_segment_point_distances': lambda ax0, *a: np.full(len(ax0), np.inf)}


def _qfn(pcb):
    """The board's one QFN."""
    (fp,) = [f for f in pcb.footprints.values() if 'QFN' in f.footprint_name.upper()]
    return fp


def escape(patch=None):
    """One under-pad escape of the QFN -> (outcome, exact pad-to-stub tests)."""
    saved = {k: getattr(qfn_fanout, k, None) for k in (patch or {})}
    calls = [0]
    real = check_drc.check_pad_segment_overlap

    def counted(*a, **k):
        calls[0] += 1
        return real(*a, **k)
    check_drc.check_pad_segment_overlap = counted
    for k, v in (patch or {}).items():
        setattr(qfn_fanout, k, v)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(BOARD)
            fp = _qfn(pcb)
            tracks, vias, dropped = qfn_fanout.generate_qfn_fanout(
                fp, pcb, layer=fp.layer, track_width=0.1, clearance=0.1,
                grid_step=0.05, escape_method='underpad', via_size=0.45,
                via_drill=0.25, allow_via_in_pad=True)
    finally:
        check_drc.check_pad_segment_overlap = real
        for k, v in saved.items():
            if v is not None:
                setattr(qfn_fanout, k, v)
    rep = qfn_fanout.LAST_UNDERPAD_REPORT
    outcome = (sorted((t['start'], t['end'], t['width'], t['layer'], t['net_id'])
                      for t in tracks),
               sorted((v['x'], v['y'], v['size'], v['drill'], v['net_id']) for v in vias),
               sorted(dropped), list(rep.get('dropped_pads', ())),
               list(rep.get('dropped_blockers', ())))
    return outcome, calls[0]


def main():
    print(f"under-pad escape of the QFN on {os.path.basename(BOARD)}")
    got, n_got = escape()
    ref, n_ref = escape(_keep_all())
    check("vias placed at all (the case exercises the loops)", len(got[1]) > 0,
          f"{len(got[1])} vias")
    check("some pads dropped (the refusal reports are exercised)", len(got[2]) > 0,
          f"{len(got[2])} dropped")
    check("identical to testing every object (tracks, vias, dropped, what refused)",
          got == ref,
          f"tracks {len(got[0])}/{len(ref[0])}, vias {len(got[1])}/{len(ref[1])}, "
          f"dropped {len(got[2])}/{len(ref[2])}")
    check("exact pad-to-stub tests at least 20x fewer", n_got * 20 <= n_ref,
          f"{n_got} vs {n_ref} testing every pad")
    bad, _ = escape(_keep_none())
    check("negative control: a prefilter keeping nothing changes the escape",
          bad != ref, f"vias {len(bad[1])} vs {len(ref[1])}, "
          f"dropped {len(bad[2])} vs {len(ref[2])}")
    print()
    if failures:
        print(f"FAILED: {len(failures)} check(s): " + '; '.join(failures))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
