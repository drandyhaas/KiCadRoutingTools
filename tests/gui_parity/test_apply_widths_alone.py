#!/usr/bin/env python3
"""A result that only makes tracks wider is applied (result_apply).

The finishing step widens power tracks where they lie. The apply step keeps such
a track, with its new width, and counted it among the unchanged ones: a result
that did nothing else read "Nothing to change", so the Autorouter tab's Apply and
a plan's finish step left every width as it was and called the step done.

ipc-migration: the live board is the stand-in of fake_ipc_board.py or, in the
api-server lane, a REAL KiCad 11.

    python3 -X utf8 tests/gui_parity/test_apply_widths_alone.py
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def main():
    try:
        import kipy                                             # noqa: F401
        import wx                                               # noqa: F401
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(os.path.abspath(__file__))
        print('SKIP: no python with wx + kipy found (this gate drives the plugin)')
        return 77
    import fake_ipc_board
    from kicad_routing_plugin.result_apply import applied_copper, plan_apply, run_apply, NOTHING_TO_CHANGE
    from kipy.board_types import BoardLayer

    d = tempfile.mkdtemp(prefix='apply_widths_')
    ids = [str(uuid.uuid4()) for _ in range(2)]
    track = [f'\t(segment\n\t\t(start 100 {y})\n\t\t(end 105 {y})\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n\t\t(net "GND")\n\t\t(uuid "{u}")\n\t)\n'
             for y, u in zip((100, 101), ids)]
    with open(BOARD, encoding='utf-8') as f:
        text = f.read().rstrip()
    assert text.endswith(')')
    live, same, result = (os.path.join(d, n + '.kicad_pcb') for n in ('live', 'same', 'result'))
    wider = track[0].replace('(width 0.2)', '(width 0.4)')
    for path, tracks in ((live, track), (same, track), (result, [wider, track[1]])):
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text[:-1] + ''.join(tracks) + ')\n')
    check(wider != track[0], 'the result differs in the width of one track alone')

    with contextlib.redirect_stdout(io.StringIO()):
        board = fake_ipc_board.install(live)
    width = lambda k: next(t.width / 1e6 for t in board.get_tracks()                             # noqa: E731
                           if t.layer == BoardLayer.BL_F_Cu and t.start.y == (100 + k) * 1000000)
    plan = plan_apply(board, same)
    check(not plan.has_changes and plan.lines() == [NOTHING_TO_CHANGE], 'the same board has nothing to change', plan.lines())
    plan = plan_apply(board, result)
    check(plan.has_changes, 'the wider track is a change', plan.copper)
    check(any('1 track(s) given another width' in l for l in plan.lines()), 'and is named', plan.lines())
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        done = run_apply(board, plan)
    check('1 unchanged track(s)/via(s) kept' in out.getvalue() and '1 track(s) given another width' in out.getvalue(),
          'and is said when applied', out.getvalue())
    check(applied_copper(done['copper']).endswith('0 removed, 1 track(s) given another width'), "and in the tabs' own words", done['copper'])
    check((width(0), width(1)) == (0.4, 0.2), 'applied: that track is wider, the other as it was', (width(0), width(1)))
    check(not plan_apply(board, result).has_changes, 'a second time there is nothing to change')
    print('\n%d failure(s)' % len(FAILURES))
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
