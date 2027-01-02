#!/usr/bin/env python3
"""progress_stages.Stages: a step of many stages reported as ONE rising fraction through the engines' one progress
mechanism, progress_callback(current, total, label) -- and gui_utils.progress_view, the one way every tab shows a report.

1. A FRACTION REPORT: total is WHOLE (1000, an int of its own type: is_fraction), current the step's fraction of it,
   the label the step's prefix, the stage's and the stage's own words, its detail after a comma.
2. SPANS NEST: a stage from a to b of its parent reports inside the parent's share; a fraction outside 0..1 is held to
   its share.
3. THE BAR ONLY RISES: a later report at a lower fraction (a stage that starts again, a share nobody counted) reports
   where the step stands, never less; a report with no fraction (None) holds the bar and shows its label.
4. THROTTLED, NEVER LATE ON A NEW STAGE: while the stage stays the same a report is passed on at most every `interval`
   seconds (its fraction still raises the bar for the next one); a new stage is passed on at once.
5. CREEP: a stage nobody counted takes a share of what is left of its parent from where the step stands (the n-th
   1/(n+2) of it), so the bar rises and never reaches the parent's end, nor stalls short of it.
6. A NESTED ENGINE'S callback(): its (i, N, label) lands inside the stage's share as `label (i/N)`; (0, 0, label)
   holds the bar; with nothing to report to it is None, and a Stages with no callback reports nothing.
7. A CALLBACK THAT RAISES never breaks the step it reports.
8. progress_view: a counted report is `label (i/N)` at i/N percent, a fraction report its label as it says it at its
   fraction, an uncounted one its label and no percent.
9. loops(): an engine whose passes each count from 1 (the BGA escape's) is heard as one rising fraction -- a new loop
   where the total changes or the count falls, each a creeping share -- its label still `label (i/N)`; an uncounted
   report holds the bar; None stays None and a wrapped callback is not wrapped twice.
10. PROGRESS LINES (a CLI run as a front-end's child): line_callback is None without the KICAD_PROGRESS_LINES knob;
   with it each report is a KRT_PROGRESS line that parse_line reads back exactly, a fraction report's total WHOLE
   again; any other line parses to None; child_run.ProgressTail follows a log file across partial writes.
11. THE STAGE CLOCK (gui_utils.tick_stage_clock, a tab's poll while its worker runs): a status line unchanged for
   STAGE_CLOCK_AFTER seconds shows the seconds after it ('... - 4 s'), counting on; the engine's next line replaces it
   and the count starts again.
12. AN ENGINE'S RUN (a_run): its loops one rising fraction, each stage ending where the engine says (upto); a run
   inside it a share of it; a deep loop's tick() counts beside what was said last, one inside another says only that it
   goes on. With neither callback nor cancel_check the engine is called as it is and tick() does nothing.
13. A CANCELLED RUN ends at its next report, or tick: RoutingCancelled, which no `except Exception` on the way holds.
14. A PROGRAM THE RUN WAITS FOR (run_child) is ended with a cancelled run, not waited for.
"""
import gc
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]

import progress_stages as PS  # noqa: E402
from progress_stages import Stages, WHOLE, is_fraction  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def recorder():
    got = []
    return got, (lambda c, t, m: got.append((c, t, m)))


def main():
    clock, real_clock = Clock(), PS.time.monotonic
    PS.time.monotonic = clock                       # (the throttle's clock, stepped by hand)

    print("1. a fraction report")
    got, cb = recorder()
    s = Stages(cb, prefix='QFN U1: ')
    s.report(0.25, 'lattice start 1/5', 'lanes 3/12')
    check("one report", len(got) == 1, got)
    c, t, m = got[0]
    check("total is WHOLE and reads as a fraction", t == 1000 and is_fraction(t) and not is_fraction(1000), (t, type(t)))
    check("current is the fraction of WHOLE", c == 250, c)
    check("label: prefix, stage, detail", m == 'QFN U1: lattice start 1/5, lanes 3/12', m)

    print("2. spans nest")
    got, cb = recorder()
    s = Stages(cb)
    inner = s.span(0.5, 1.0, 'rungs: ').span(0.5, 1.0, 'rung 1/2: ')
    inner.report(0.5, 'laying')
    check("a quarter of a quarter past the half: 875", got[-1][0] == 875, got[-1])
    check("prefixes nest", got[-1][2] == 'rungs: rung 1/2: laying', got[-1][2])
    clock.t += 1
    inner.report(7.0, 'laying')
    check("a fraction past 1 is held to the span's end", got[-1][0] == 1000, got[-1])

    print("3. the bar only rises")
    got, cb = recorder()
    s = Stages(cb)
    s.report(0.6, 'a')
    s.report(0.2, 'b')
    s.report(None, 'c')
    check("a lower fraction reports where the step stands", [g[0] for g in got] == [600, 600, 600], got)
    check("a None fraction still shows its label", got[-1][2] == 'c', got[-1])

    print("4. throttled, never late on a new stage")
    got, cb = recorder()
    s = Stages(cb, interval=0.25)
    for i in range(10):
        s.report(i / 10, 'laying', f'lanes {i}/10')          # (no time passes)
    check("the same stage within the interval: passed on once", len(got) == 1, got)
    s.report(0.95, 'pass 1/4')
    check("a new stage at once, at the fraction the dropped reports raised it to", len(got) == 2 and got[-1][0] == 950,
          got)
    clock.t += 0.3
    s.report(0.96, 'pass 1/4', 'lanes 9/10')
    check("the same stage after the interval: passed on", len(got) == 3 and got[-1][2] == 'pass 1/4, lanes 9/10', got)

    print("5. creep")
    got, cb = recorder()
    s = Stages(cb)
    later = s.span(0.7, 0.9)
    s.report(0.7, 'first lattice done')
    seen = []
    for i in range(40):
        clock.t += 1
        later.creep(f'rung {i}: ').report(1.0, 'laying')
        seen.append(later.at())
    check("each creep rises", all(b > a for a, b in zip(seen, seen[1:])), seen)
    check("and never reaches the parent's end", seen[-1] < 1.0 and got[-1][0] < 900, (seen[-1], got[-1][0]))
    check("after n of them 1/(n+1) of the parent is left", abs((1.0 - seen[-1]) - 1.0 / 41) < 1e-9, seen[-1])
    check("the reports never fall", all(b[0] >= a[0] for a, b in zip(got, got[1:])), got)
    check("its prefix", got[-1][2] == 'rung 39: laying', got[-1][2])

    print("6. a nested engine's callback")
    got, cb = recorder()
    s = Stages(cb, prefix='QFN U1: ')
    nested = s.span(0.9, 1.0).callback()
    nested(5, 10, 'QFN fanout U1: stub 5')
    check("its (i, N) inside the share, its label as it says it",
          got[-1][0] == 950 and got[-1][2] == 'QFN fanout U1: stub 5 (5/10)', got[-1])
    nested(0, 0, 'QFN fanout U1: analyzing')
    check("(0, 0, label) holds the bar", got[-1][0] == 950 and got[-1][2] == 'QFN fanout U1: analyzing', got[-1])
    check("nothing to report to: callback() is None", Stages().callback() is None and Stages(None).span(0, 1).callback()
          is None)
    Stages().report(0.5, 'x')
    check("a Stages with no callback reports nothing (and is inactive)", not Stages().active and s.active)

    print("7. a callback that raises")

    def bad(*_a):
        raise RuntimeError('a dead widget')
    try:
        Stages(bad).report(0.5, 'x')
        ok = True
    except Exception:                                              # noqa: BLE001
        ok = False
    check("never breaks the step", ok)

    print("8. progress_view")
    from kicad_routing_plugin.gui_utils import progress_view
    check("a counted report", progress_view(3, 12, '/NET') == (25, '/NET (3/12)'), progress_view(3, 12, '/NET'))
    check("a fraction report", progress_view(523, WHOLE, 'QFN U1: lattice start 2/5') == (52, 'QFN U1: lattice start 2/5'),
          progress_view(523, WHOLE, 'QFN U1: lattice start 2/5'))
    check("an uncounted report", progress_view(0, 0, 'gridding') == (None, 'gridding'))
    check("a count past its total held to 100", progress_view(14, 12, 'x')[0] == 100)

    print("9. loops()")
    got, cb = recorder()
    lp = PS.loops(cb)
    for n, tot in ((1, 4), (2, 4), (4, 4), (1, 3), (3, 3), (1, 3), (2, 3)):
        clock.t += 1
        lp(n, tot, 'escape')
    vals = [g[0] for g in got]
    check("every report a fraction report", all(is_fraction(g[1]) for g in got), got)
    check("one rising fraction across three loops", all(b >= a for a, b in zip(vals, vals[1:])) and vals[-1] > vals[2],
          vals)
    check("the label keeps its count", got[-1][2] == 'escape (2/3)', got[-1])
    lp(0, 0, 'gridding')
    check("an uncounted report holds the bar", got[-1][0] == vals[-1] and got[-1][2] == 'gridding', got[-1])
    check("None stays None, a wrapped callback is not wrapped twice", PS.loops(None) is None and PS.loops(lp) is lp)

    print("10. progress lines")
    import io
    os.environ.pop('KICAD_PROGRESS_LINES', None)
    import env_knobs
    env_knobs.refresh()
    check("no knob: line_callback is None", PS.line_callback() is None)
    os.environ['KICAD_PROGRESS_LINES'] = '1'
    env_knobs.refresh()
    buf = io.StringIO()
    lc = PS.line_callback(stream=buf)
    lc(3, 12, '/NET (A)')
    clock.t += 1
    lc(612, WHOLE, 'QFN U1: lattice start 2/5: laying, lanes 31/42')
    lines = buf.getvalue().splitlines()
    back = [PS.parse_line(ln) for ln in lines]
    check("two lines, read back exactly", back == [(3, 12, '/NET (A)'),
                                                    (612, 1000, 'QFN U1: lattice start 2/5: laying, lanes 31/42')],
          lines)
    check("a fraction line's total reads as WHOLE again", is_fraction(back[1][1]) and not is_fraction(back[0][1]))
    check("any other line is None", PS.parse_line('QFN_FANOUT_PATH U1: lattice') is None
          and PS.parse_line('KRT_PROGRESS x/y z') is None)
    import tempfile
    from kicad_routing_plugin.child_run import ProgressTail
    d = tempfile.mkdtemp()
    path = os.path.join(d, 'step.log')
    with open(path, 'w') as fh:
        fh.write('routing...\n' + PS.format_line(5, 10, '/A') + '\nKRT_PROG')
    pt = ProgressTail(path)
    check("a tail reads the last whole progress line", pt.poll() and pt.report == (5, 10, '/A'), pt.report)
    with open(path, 'a') as fh:
        fh.write('RESS 7/10 /B\n')
    check("...and the line a later write completes", pt.poll() and pt.report == (7, 10, '/B'), pt.report)
    check("nothing new: no change", not pt.poll())
    os.environ.pop('KICAD_PROGRESS_LINES', None)
    env_knobs.refresh()

    print("11. the stage clock")
    from kicad_routing_plugin import gui_utils

    class Label:
        def __init__(self, s_):
            self.s = s_

        def GetLabel(self):
            return self.s

        def SetLabel(self, s_):
            self.s = s_

    class Tab:
        pass
    real_mono = gui_utils.__dict__.get('time')
    import time as _t
    _t_mono = _t.monotonic
    _t.monotonic = clock
    try:
        tab, lab = Tab(), Label('Plane finalize: KiCad-oracle round 1...')
        gui_utils.tick_stage_clock(tab, lab)
        clock.t += 1
        gui_utils.tick_stage_clock(tab, lab)
        check("under STAGE_CLOCK_AFTER: the line as the engine said it", lab.s == 'Plane finalize: KiCad-oracle round 1...',
              lab.s)
        clock.t += 3
        gui_utils.tick_stage_clock(tab, lab)
        check("past it: the seconds after it", lab.s == 'Plane finalize: KiCad-oracle round 1... - 4 s', lab.s)
        clock.t += 2
        gui_utils.tick_stage_clock(tab, lab)
        check("counting on", lab.s == 'Plane finalize: KiCad-oracle round 1... - 6 s', lab.s)
        lab.SetLabel('GND (3/9)')
        clock.t += 1
        gui_utils.tick_stage_clock(tab, lab)
        clock.t += 1
        gui_utils.tick_stage_clock(tab, lab)
        check("the engine's next line replaces it, the count starts again", lab.s == 'GND (3/9)', lab.s)
    finally:
        _t.monotonic = _t_mono
    del real_mono

    print("12. an engine's run")
    from progress_stages import a_run, loops, tick, ticking, upto

    @a_run
    def lap(progress_callback=None, cancel_check=None):
        for i in range(3):
            clock.t += 1
            progress_callback(i + 1, 3, 'lap net')

    @a_run
    def engine(progress_callback=None, cancel_check=None):
        if progress_callback is None:
            tick(1, 2)
            return 'alone'
        upto(progress_callback, 0.5, 1)
        for i in range(4):
            clock.t += 1
            progress_callback(i + 1, 4, 'net')
        upto(progress_callback, 0.6)
        progress_callback(0, 0, 'Cleanup: graze prune...')
        for turn in ticking(range(5)):
            for _b in ticking(range(3)):
                clock.t += 1 if turn == 4 else 0.15
                for _c in ticking(range(2)):
                    clock.t += 0.15
        upto(progress_callback, 1.0)
        lap(progress_callback=lambda c, t, m: progress_callback(c, t, f'Final reconcile: {m}'))
        lap(progress_callback=lambda c, t, m: progress_callback(c, t, f'Final reconcile: {m}'))
        return 'done'
    check("with neither callback nor cancel_check: the engine alone", engine() == 'alone')
    got, cb = recorder()
    check("its result is its own", engine(progress_callback=cb) == 'done')
    vals = [g[0] for g in got]
    check("one rising fraction", all(is_fraction(g[1]) for g in got) and all(b >= a for a, b in zip(vals, vals[1:])), vals)
    nets = [g[0] for g in got if g[2].startswith('net ')]
    check("the one loop of a stage fills it, up to where the engine said", nets == [125, 250, 375, 500], nets)
    prune = [(g[0], g[2]) for g in got if g[2].startswith('Cleanup')]
    check("the outer deep loop's count beside the stage's name, the one inside it beside that where a turn takes long",
          {m for _v, m in prune} == {'Cleanup: graze prune...', 'Cleanup: graze prune (5/5), 2/3', 'Cleanup: graze prune (5/5), 3/3'}
          | {f'Cleanup: graze prune ({i}/5)' for i in range(1, 6)}, sorted({m for _v, m in prune}))
    check("a stage is not left before the engine says so", max(v for v, _m in prune) <= 600, prune[-1])
    laps = [(g[0], g[2]) for g in got if g[2].startswith('Final')]
    check("a run inside the run: its label with its own count, its share rising, a second one after the first",
          laps[0][1] == 'Final reconcile: lap net (1/3)' and laps[2][0] < laps[3][0] < laps[5][0] < 1000, laps)
    check("a callback is wrapped once", loops(loops(cb)) is not None and isinstance(loops(cb), PS._Loops))

    print("13. a cancelled run")
    from routing_exceptions import RoutingCancelled
    asked = {'n': 0, 'at': 3}

    def cancelled():
        asked['n'] += 1
        return asked['n'] >= asked['at']

    @a_run
    def stubborn(ticks, progress_callback=None, cancel_check=None):
        for i in range(10):
            clock.t += 1
            try:
                tick(i, 10) if ticks else progress_callback(i, 10, 'net')
            except Exception:                                          # noqa: BLE001
                pass            # (a pass that goes on without a step that failed)
        return 'to the end'
    for ticks in (False, True):
        asked['n'] = 0
        try:
            ended = stubborn(ticks, cancel_check=cancelled)
        except RoutingCancelled:
            ended = 'cancelled'
        check(f"ends at its next {'tick' if ticks else 'report'}, through an `except Exception`",
              ended == 'cancelled' and asked['n'] == 3, (ended, asked['n']))
    check("...and the thread has no run left", getattr(PS._NOW, 'run', None) is None)

    print("14. a program the run waits for")
    PS.time.monotonic = real_clock
    sleeper = [sys.executable, '-c', 'import os, time; print(os.getpid(), flush=True); time.sleep(60)']
    quick_ = [sys.executable, '-c', 'import sys; print("out"); print("err", file=sys.stderr); sys.exit(5)']

    @a_run
    def waits(argv, progress_callback=None, cancel_check=None):
        return PS.run_child(argv, timeout=50)
    r = waits(quick_, cancel_check=lambda: False)
    alone = PS.run_child(quick_, timeout=50)
    check("its exit and output as subprocess.run gives them, in a run and out of one",
          [(x.returncode, x.stdout.strip(), x.stderr.strip()) for x in (r, alone)] == [(5, 'out', 'err')] * 2, (r, alone))
    t0 = real_clock()
    started, was_popen = [], PS.subprocess.Popen

    def popen(*a, **k):
        started.append(was_popen(*a, **k))
        return started[-1]
    PS.subprocess.Popen = popen
    try:
        waits(sleeper, cancel_check=lambda: real_clock() - t0 > 0.5)
        ended = 'waited'
    except RoutingCancelled:
        ended = 'cancelled'
    finally:
        PS.subprocess.Popen = was_popen
    check("a cancelled run ends it instead of waiting", ended == 'cancelled' and real_clock() - t0 < 20
          and len(started) == 1 and started[0].poll() is not None, (ended, round(real_clock() - t0, 1)))

    print("15. Python looks for cycles of objects seldom while a run lasts")
    was, seen = gc.get_threshold(), []

    @a_run
    def inner():
        seen.append(gc.get_threshold())

    @a_run
    def outer(fail=False):
        inner()
        seen.append(gc.get_threshold())
        if fail:
            raise ValueError
    outer()
    after = gc.get_threshold()
    try:
        outer(True)
    except ValueError:
        pass
    # (the third number of some Pythons is 0 whatever is set)
    check("in a run and in one within it, and as often as before after the last of them, one that failed too",
          {s[:2] for s in seen} == {PS.SELDOM[:2]} and was == after == gc.get_threshold() and was[:2] != PS.SELDOM[:2],
          (was, seen, after, gc.get_threshold()))

    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): " + '; '.join(FAILS))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
