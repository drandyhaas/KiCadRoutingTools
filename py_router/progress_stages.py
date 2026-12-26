"""Progress for a long engine step of many stages, through the one mechanism every engine already reports by:
``progress_callback(current, total, label)``.

An engine loop reports ``(i, N, label)``, and a front shows the label with ``(i/N)`` and its bar at i/N. A step made of
stages whose lengths are not known before they run -- the QFN lattice: a lattice of several starts, then the rungs of
its ladder, the pairs, the stub fanout for the lanes it left -- has no one N. ``Stages`` maps such a step's stages onto
ONE fraction that only rises, and reports it as ``(current, WHOLE, label)``. WHOLE is 1000, an int of its own type: a
front that knows it (``is_fraction``) shows the label alone -- the label says its own counts, 'QFN U3: lattice start
2/5, lanes 31/42' -- with its bar at current/WHOLE; a front that does not shows '(612/1000)' after the label, which is
still true.

A stage is mapped into its parent's share (``span``), or -- where nobody knows how many will follow (a rung, a lane
laid again) -- into part of what is left of it (``creep``: the n-th such stage of a parent 1/(n+2) of what is left, so
after n of them 1/(n+1) of it is), so the bar keeps rising and never reaches the parent's end before the parent says
so. ``callback()`` hands a nested engine that reports ``(i, N, label)`` itself a callback that
lands inside the stage's share.

Cheap: with no callback a report is one test. With one, the callback is called at once when the stage changes and at
most every ``interval`` seconds while it stays the same, so a loop may report every turn.
"""
import functools
import re
import subprocess
import threading
import time

from routing_exceptions import RoutingCancelled


class _Whole(int):
    """The total of a fraction report (WHOLE): the label carries its own counts."""
    __slots__ = ()


#: The total of every report a Stages makes: the bar at current/WHOLE, the label shown as it is.
WHOLE = _Whole(1000)


def is_fraction(total):
    """Whether a report's TOTAL is WHOLE: its label says its own counts, its current/total is the step's fraction."""
    return isinstance(total, _Whole)


class _Root:
    __slots__ = ('cb', 'prefix', 'interval', 'key', 't', 'val')

    def __init__(self, cb, prefix, interval):
        self.cb, self.prefix, self.interval = cb, prefix, interval
        self.key, self.t, self.val = None, 0.0, 0.0         # (val: the step's fraction so far, 0..1)


class Stages:
    """A step's progress, or a stage's within it: ``report(frac, stage, detail)`` with ``frac`` the fraction of THIS
    stage done (None: where it stands), ``stage`` what it is doing (a new one is reported at once) and ``detail`` its
    count ('lanes 31/42', reported at most every ``interval`` seconds). ``Stages(None)`` reports nothing."""

    __slots__ = ('_r', 'lo', 'hi', 'prefix', '_crept')

    def __init__(self, callback=None, prefix='', interval=0.25, _root=None, _lo=0.0, _hi=1.0, _prefix=''):
        self._r = _root if _root is not None else _Root(callback, prefix, interval)
        self.lo, self.hi, self.prefix, self._crept = _lo, _hi, _prefix, 0

    @property
    def active(self):
        return self._r.cb is not None

    def span(self, a, b, prefix=''):
        """The stage from ``a`` to ``b`` of this one (fractions of it); its labels after ``prefix``."""
        w = self.hi - self.lo
        return Stages(_root=self._r, _lo=self.lo + w * max(0.0, min(1.0, a)), _hi=self.lo + w * max(0.0, min(1.0, b)),
                      _prefix=self.prefix + prefix)

    def at(self):
        """Where the step stands, as a fraction of this stage (0..1)."""
        w = self.hi - self.lo
        if w <= 0:
            return 1.0
        return max(0.0, min(1.0, (self._r.val - self.lo) / w))

    def creep(self, prefix='', share=None):
        """A stage nobody counted before it runs: ``share`` of what is left of this one, from where the step stands --
        by default the n-th one 1/(n+2)."""
        p = self.at()
        if share is None:
            share = 1.0 / (self._crept + 2)
            self._crept += 1
        return self.span(p, p + (1.0 - p) * share, prefix)

    def report(self, frac, stage, detail=''):
        if self._r.cb is not None:
            key = self.prefix + stage
            self._emit(frac, key, self._r.prefix + key + (', ' + detail if detail else ''))

    def _emit(self, frac, key, text):
        r = self._r
        if frac is not None:
            v = self.lo + (self.hi - self.lo) * max(0.0, min(1.0, frac))
            if v > r.val:
                r.val = min(v, 1.0)
        now = time.monotonic()
        if key == r.key and now - r.t < r.interval:
            return
        r.key, r.t = key, now
        try:
            r.cb(int(WHOLE * r.val), WHOLE, text)
        except Exception:                                                  # noqa: BLE001
            pass                    # (a report never breaks the step it reports)

    def callback(self):
        """A ``progress_callback(current, total, label)`` for a nested engine: its ``(i, N)`` lands inside this stage's
        share and its label is shown as it says it, ``label (i/N)`` (it names its own part); ``(0, 0, label)`` holds the
        bar where it stands. None when nothing reports."""
        if self._r.cb is None:
            return None

        def cb(current, total, label=''):
            label = str(label)
            if total and not is_fraction(total):
                text = f'{label} ({current}/{total})'
                self._emit(current / float(total), text, text)
            else:
                self._emit(current / float(total) if total else None, label, label)
        return cb


class _Loops:
    """What loops() hands an engine (its text): a progress_callback that maps every loop it hears onto one fraction."""
    __slots__ = ('whole', 'stage', 'part', 'left', 'cancel', 'loop', 'total', 'cur', 'said', 'named', 'text', 'inner', 't')

    def __init__(self, callback, cancel):
        self.whole = self.stage = self.part = Stages(callback)
        self.left, self.cancel = None, cancel
        self.loop = self.total = self.cur = None
        self.said = self.text = ''             # (its last report, and as a tick showed it last: with a count)
        self.named, self.inner, self.t = True, False, 0.0

    def ask(self):
        if self.cancel is not None and self.cancel():
            raise RoutingCancelled('cancelled')

    def upto(self, frac, n_loops, within):
        of = self.stage if within else self.whole
        at = of.at()
        self.part, self.left, self.loop = of.span(at, max(at, frac)), n_loops, None
        if not within:
            self.stage = self.part

    def _next(self):
        if self.left:
            self.left -= 1
            return self.part.creep(share=1.0 / (self.left + 1))
        return self.part.creep()

    def _count(self, current, total, text):
        if self.loop is None or total != self.total or current < self.cur:
            self.loop = self._next()
        self.total, self.cur, self.text = total, current, text
        self.loop._emit(current / float(total), text, text)

    def __call__(self, current, total, label=''):
        self.ask()
        self.said, self.t = str(label), time.monotonic()
        self.text = self.said
        if not total:
            self.named, self.loop = True, None
            self.part.report(None, self.said)
            return
        if self.named:
            self.named, self.loop = False, None
        if not is_fraction(total):          # (a nested run's label says its own counts)
            self.said = f'{self.said} ({current}/{total})'
        self._count(current, total, self.said)

    def tick(self, current, total):
        now = time.monotonic()
        if now - self.t < 0.1:
            return
        self.t = now
        self.ask()
        if total and self.named:
            self._count(current, total, f"{self.said.rstrip('.')} ({current}/{total})")
            return
        if total:
            self.text = f'{self.said}, {current}/{total}'
        at = self.part.at()
        self.part._emit(at + 0.01 * (1.0 - at), self.text, self.text)


def loops(callback, cancel=None):
    """``callback`` (a progress_callback) for an engine that reports several counted loops in turn -- a pass over the
    balls, then another, each ``(i, N, label)`` from 1 again: each loop a creeping share of one rising fraction
    (Stages.creep: the bar never falls back when the next loop starts at 1), reported as fraction reports, the label
    ``label (i/N)``; an uncounted report holds the bar and shows its label. A loop starts again where the total
    changes or the count falls. None for None; a callback that is one already, as it is.

    CANCEL, the caller's ``cancel_check``: asked at every report, which raises RoutingCancelled where it says so."""
    if isinstance(callback, _Loops):
        return callback
    return _Loops(callback, cancel) if callback is not None or cancel is not None else None


# --------------------------------------------------------------------------- an engine's run
_NOW = threading.local()                    # (`run`: the _Loops of the engine at work on this thread)


def a_run(engine):
    """AN ENGINE'S ENTRY (a decorator): its ``progress_callback`` hears the run as one rising fraction, whatever loops
    it is made of (loops), and each report is a place where the run its caller cancelled (``cancel_check``) ends --
    RoutingCancelled, out of the engine to the caller, who throws the run away. The engine says which part of the run
    its loops fill (upto), and a loop deep inside, which is handed no callback, says it goes on (tick). With neither
    callback nor cancel_check given -- a command line's run -- it is the engine alone."""
    @functools.wraps(engine)
    def run(*args, progress_callback=None, cancel_check=None, **kw):
        if progress_callback is None and cancel_check is None:
            return engine(*args, **kw)
        outer = getattr(_NOW, 'run', None)
        _NOW.run = _Loops(progress_callback, cancel_check)
        try:
            return engine(*args, progress_callback=_NOW.run, cancel_check=cancel_check, **kw)
        finally:
            _NOW.run = outer
    return run


def upto(progress_callback, frac, n_loops=None, within=False):
    """What an engine's run (a_run) reports from here on ends at the fraction FRAC of it -- WITHIN: of the stage the
    last such word began. N_LOOPS: how many counted loops that is, where it is known (1: the loop fills the stage);
    None: each takes part of what is left."""
    if isinstance(progress_callback, _Loops):
        progress_callback.upto(frac, n_loops, within)


def tick(current=None, total=None):
    """A loop at work deep inside an engine's run: the run is asked whether it is cancelled, and the window shows it
    going on -- CURRENT of TOTAL beside what the engine said last, or the bar a hair further. Ten times a second at
    most, and nothing at all outside a run a front-end started, so a loop may say it every turn."""
    run = getattr(_NOW, 'run', None)
    if run is not None:
        run.tick(current, total)


def ticking(items):
    """ITEMS, one tick() each: ``for net in ticking(nets)``. The outermost such loop of what the engine said last
    counts; one inside it, or one an engine has said something else in since, says only that it goes on."""
    run = getattr(_NOW, 'run', None)
    if run is None:
        yield from items
        return
    said, total, was = run.said, len(items), run.inner
    run.inner = True
    try:
        for i, item in enumerate(items):
            run.tick(*((None, None) if was or run.said != said else (i + 1, total)))
            yield item
    finally:
        run.inner = was


def run_child(argv, timeout=None, **kw):
    """``subprocess.run(argv, capture_output=True, text=True, timeout=timeout, **kw)`` for a program an engine's run
    waits for (KiCad's zone filler, its DRC): the wait ticks, and a cancelled run ends the program instead of waiting."""
    if getattr(_NOW, 'run', None) is None:
        return subprocess.run(argv, capture_output=True, text=True, timeout=timeout, **kw)
    with subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, **kw) as child:
        t0 = time.monotonic()
        try:
            while True:
                try:
                    out, err = child.communicate(timeout=0.2)
                    return subprocess.CompletedProcess(argv, child.returncode, out, err)
                except subprocess.TimeoutExpired:
                    if timeout is not None and time.monotonic() - t0 > timeout:
                        raise subprocess.TimeoutExpired(argv, timeout) from None
                    tick()
        except BaseException:
            child.kill()
            raise


# --------------------------------------------------------------------------- a CLI run as a front-end's child
#: A progress line's tag: ``KRT_PROGRESS <current>/<total>[*] <label>`` ('*': a fraction report, total WHOLE).
LINE_TAG = 'KRT_PROGRESS'


def format_line(current, total, label):
    """One report as the line a front-end that runs the CLI as a child reads (parse_line)."""
    return f"{LINE_TAG} {int(current)}/{int(total)}{'*' if is_fraction(total) else ''} {label}"


def parse_line(line):
    """``(current, total, label)`` of a progress line (format_line), a fraction report's total WHOLE; None for any
    other line."""
    s = line.strip()
    if not s.startswith(LINE_TAG + ' '):
        return None
    head, _sp, label = s[len(LINE_TAG) + 1:].partition(' ')
    frac = head.endswith('*')
    c, _sl, t = head.rstrip('*').partition('/')
    try:
        c, t = int(c), int(t)
    except ValueError:
        return None
    return c, (_Whole(t) if frac else t), label


def line_callback(stream=None, interval=0.25):
    """The progress_callback a CLI main hands its engine: with the KICAD_PROGRESS_LINES knob on -- a front-end running
    the CLI as a child sets it (the Autorouter tab, the Fanout tab's lattice child) -- each report a format_line line on
    stdout, flushed -- at most every ``interval`` seconds while the same loop goes on: a counted report's total, a
    fraction report's label but for its numbers; an uncounted one (a stage's name) as it comes; without the knob None,
    and the run prints what it always printed."""
    import env_knobs
    if not getattr(env_knobs, 'PROGRESS_LINES', False):
        return None
    import sys
    # (the stream as the main has it now: a stage that hushes its own prints -- the lattice redirects stdout while it
    # lays -- must not hush its progress)
    out = stream or sys.stdout
    last = {'t': 0.0, 'loop': None}

    def cb(current, total, label=''):
        now = time.monotonic()
        loop = re.sub(r'\d+', '', str(label)) if is_fraction(total) else total
        if total and loop == last['loop'] and now - last['t'] < interval:
            return
        last['t'], last['loop'] = now, loop
        try:
            out.write(format_line(current, total, label) + '\n')
            out.flush()
        except Exception:                                                  # noqa: BLE001
            pass
    return cb
