#!/usr/bin/env python3
"""#2118: an A/B pair whose two arms graded the copper web at different floors does not count the web delta.

    python3 tests/test_2118_web_floor_compare.py

Each arm's `kicad_connection_width` is graded at that arm's OWN floor (`connection_width_min`, its .kicad_pro's
min_track_width), and the post-route ledger lowers that floor to the thinnest track the run laid. An arm that avoids
one thin escalated track therefore grades its copper on a stricter ruler, and `compare()` read the difference as a web
regression. Measured on one corpus board: before arm floor 0.0889 -> 0 web items, after arm floor 0.1 -> 1; the after
copper graded at the before arm's floor -> 0.

Rows:
 1. floors differ, web 0 -> 1: no regression, and the row says the floors differ and the delta was not counted;
 2. one floor, web 0 -> 1: still a regression (the over-reach detector);
 3. one arm with no recorded floor: counted as before;
 4. ab_wave_report, whose grading must not diverge from compare(), takes the web delta from the same rule.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('', 'py_router', 'py_tools', 'tests/stress'):
    _q = os.path.join(ROOT, _p)
    if _q not in sys.path:
        sys.path.insert(0, _q)

import ab_replay_grade as A  # noqa: E402

fails = []


def check(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f"   [{detail}]" if detail else ''))
    if not cond:
        fails.append(name)


def _row(web, floor):
    return {"board": "b", "chain_complete": True, "drc": 0, "drc_real": 0, "conn": 0, "nets_incomplete": 0,
            "completion_pct": 100.0, "diff_pairs_coupled": 0, "diff_pairs_total": 0, "total_seconds": 1.0,
            "peak_rss_mb": 1.0, "time_by_tool": {}, "peak_by_tool": {}, "graded_clearance": 0.09,
            "kicad_connection_width": web, "connection_width_min": floor}


def compare_text(old_row, new_row):
    d = tempfile.mkdtemp(prefix='t2118_')
    po, pn = os.path.join(d, 'o.json'), os.path.join(d, 'n.json')
    open(po, 'w').write(json.dumps([old_row]))
    open(pn, 'w').write(json.dumps([new_row]))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        A.compare(po, pn)
    return out.getvalue()


def main():
    t = compare_text(_row(0, 0.0889), _row(1, 0.1))
    check("1. floors differ: no regression", "no regression" in t and "REGRESSION" not in t.replace("no regression", ""),
          t.strip().splitlines()[-1])
    check("1. ...the web delta is not counted", "connection_width +0" in t)
    check("1. ...and the row says why", "web floors differ 0.0889 vs 0.1" in t)
    t = compare_text(_row(0, 0.1), _row(1, 0.1))
    check("2. one floor: a web regression still counts", "connection_width +1" in t and "==>  REGRESSION" in t,
          t.strip().splitlines()[-1])
    check("2. ...and no floors note", "web floors differ" not in t)
    t = compare_text(_row(0, None), _row(1, 0.1))
    check("3. a floor not recorded on one side: counted as before", "connection_width +1" in t)
    import ab_wave_report as W
    check("4. ab_wave_report reads the same web rule", W.web_delta is A.web_delta
          and A.web_delta(_row(0, 0.0889), _row(1, 0.1)) == (0, (0.0889, 0.1))
          and A.web_delta(_row(0, 0.1), _row(1, 0.1)) == (1, None))
    if fails:
        print(f"FAIL: {len(fails)} check(s)")
        return 1
    print("PASS: two web floors are two rulers; the web delta is counted only at one floor")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
