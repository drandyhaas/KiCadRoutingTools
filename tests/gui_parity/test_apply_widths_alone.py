#!/usr/bin/env python3
"""A result that only makes tracks wider is applied (result_apply).

The finishing step widens power tracks where they lie. The apply step keeps such
a track, with its new width, and counted it among the unchanged ones: a result
that did nothing else read "Nothing to change", so the Autorouter tab's Apply and
a plan's finish step left every width as it was and called the step done.

    python3 -X utf8 tests/gui_parity/test_apply_widths_alone.py
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def main():
    try:
        import pcbnew
    except ImportError:
        import subprocess
        from kicad_exact_fill import find_kicad_python
        kpy = find_kicad_python()
        if kpy is None or os.path.realpath(kpy) == os.path.realpath(sys.executable):
            print('SKIP: no python with pcbnew found')
            return 77
        return subprocess.run([kpy, '-X', 'utf8', os.path.abspath(__file__)]).returncode
    for p in ('', 'py_placer', 'py_tools'):
        sys.path.insert(0, os.path.join(REPO, p))
    from kicad_routing_plugin.result_apply import applied_copper, plan_apply, run_apply, NOTHING_TO_CHANGE

    d = tempfile.mkdtemp(prefix='apply_widths_')
    try:
        board = pcbnew.LoadBoard(BOARD)
        uuid = []
        for y in (100, 101):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pcbnew.VECTOR2I_MM(100, y)); t.SetEnd(pcbnew.VECTOR2I_MM(105, y))
            t.SetWidth(pcbnew.FromMM(0.2)); t.SetLayer(pcbnew.F_Cu)
            board.Add(t)
            uuid.append(t.m_Uuid.AsString())
        live, result = os.path.join(d, 'live.kicad_pcb'), os.path.join(d, 'result.kicad_pcb')
        pcbnew.SaveBoard(live, board)
        text = open(live, encoding='utf-8').read()
        old = next(m.group(0) for m in re.finditer(r'\(segment\b.*?\n\t\)', text, re.S) if uuid[0] in m.group(0))
        new = old.replace('(width 0.2)', '(width 0.4)')
        for path, body in ((result, text.replace(old, new)), (os.path.join(d, 'same.kicad_pcb'), text)):
            with open(path, 'w', encoding='utf-8') as f:
                f.write(body)
            shutil.copy(os.path.splitext(live)[0] + '.kicad_pro', os.path.splitext(path)[0] + '.kicad_pro')
        check(new != old, 'the result differs in the width of one track alone')

        board = pcbnew.LoadBoard(live)
        width = lambda k: next(round(pcbnew.ToMM(t.GetWidth()), 4) for t in board.GetTracks()      # noqa: E731
                               if t.m_Uuid.AsString() == uuid[k])
        plan = plan_apply(board, os.path.join(d, 'same.kicad_pcb'), pcbnew)
        check(not plan.has_changes and plan.lines() == [NOTHING_TO_CHANGE], 'the same board has nothing to change', plan.lines())
        plan = plan_apply(board, result, pcbnew)
        check(plan.has_changes, 'the wider track is a change', plan.copper)
        check(any('1 track(s) given another width' in l for l in plan.lines()), 'and is named', plan.lines())
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            done = run_apply(board, plan, pcbnew)
        check('1 unchanged track(s)/via(s) kept' in out.getvalue() and '1 track(s) given another width' in out.getvalue(), 'and is said when applied', out.getvalue())
        check(applied_copper(done['copper']).endswith('0 removed, 1 track(s) given another width'), "and in the tabs' own words", done['copper'])
        check((width(0), width(1)) == (0.4, 0.2), 'applied: that track is wider, the other as it was', (width(0), width(1)))
        check(not plan_apply(board, result, pcbnew).has_changes, 'a second time there is nothing to change')
    finally:
        shutil.rmtree(d, ignore_errors=True)
    print('\n%d failure(s)' % len(FAILURES))
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
