"""WHO SAYS WHICH OF THE BOARD'S RULES A RUN DOES NOT HOLD, AND WHEN.

Every step reads the board's rules (its `.kicad_dru` and its project) through
one place, `kicad_dru.install_layer_clearances`. That read says on the console
what the step holds of them and what it does not (`NOT honoured`, `RULE
GUARD`), and with KICAD_RULES_STRICT=1 it refuses to go on where a rule is not
held (`design_rules.say_rules`). Not every read may speak:

- A READ FOR A QUESTION OF ITS OWN (`quietly`): in which rule regions does this
  part stand, what do the net classes and rules ask of these two nets. It
  prints nothing, and as nobody hears it, it leaves no trace: no line is
  recorded as said, and nothing is refused. This is the one way to read
  quietly. A bare `redirect_stdout` threw the report away and recorded it as
  printed, so the step's own read had nothing left to say (#2291).
- AN ENGINE CALLED BY ANOTHER (`a_run`): the rescue's fan-out inside a route
  run, a lap of the route step over the board it has just written. The first
  read of a run speaks for all of it. An inner engine need not hold by itself a
  rule the outer one holds, by a gate on the copper it is handed.
- A STEP THAT SPEAKS IN ITS OWN WORDS (`spoken_for`): a fan-out, which knows
  what it held when its copper is laid (`fanout_rules`), and the bus step.

What is said once is said once a run, and once a process outside of one: the
plugin runs many steps in one process, and each says there what it says on the
command line, where it is a process of its own.
"""
import contextlib
import functools
import io
import threading

#: the quiet reads at work. The process's, as the stdout they turn away is: a
#: line another thread prints meanwhile is lost with theirs, so it is not
#: recorded as said either.
_QUIET = []
_HERE = threading.local()           # .run: the run at work on this thread


class _Run:
    """One run of an engine, with every engine it calls: the lines ``said`` in
    it, and whether its rules were ``spoken`` of."""

    def __init__(self):
        self.said = set()
        self.spoken = False


def _run():
    return getattr(_HERE, 'run', None)


@contextlib.contextmanager
def a_run():
    """An engine at work. An engine another one calls is part of its run."""
    if _run() is not None:
        yield
        return
    _HERE.run = _Run()
    try:
        yield
    finally:
        _HERE.run = None


def one_run(engine):
    """`a_run` as a decorator, for an engine whose entry is not
    `progress_stages.a_run`'s."""
    @functools.wraps(engine)
    def run(*args, **kw):
        with a_run():
            return engine(*args, **kw)
    return run


@contextlib.contextmanager
def quietly():
    """A read of the board's rules for a question of its own: it prints
    nothing, records nothing as said and refuses nothing."""
    _QUIET.append(None)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            yield
    finally:
        _QUIET.pop()


@contextlib.contextmanager
def spoken_for():
    """The rules are, or will be, spoken of by the caller: what runs inside
    neither reports on them nor refuses by them. It prints all else it has to
    say."""
    with a_run():
        run = _run()
        was, run.spoken = run.spoken, True
        try:
            yield
        finally:
            run.spoken = was


def speaks() -> bool:
    """Is the report on the board's rules this read's to make?"""
    run = _run()
    return not _QUIET and not (run is not None and run.spoken)


def spoken() -> None:
    """The report is made: no later read of this run makes another."""
    run = _run()
    if run is not None:
        run.spoken = True


def once(said: set, key) -> bool:
    """Is a line that is said once to be said now? ``said`` is its record (a
    module's set of keys). Yes the first time in a run, and outside of a run
    the first time in the process; never in a quiet read, which leaves the
    record as it was."""
    if _QUIET:
        return False
    run = _run()
    known = key in said if run is None else (id(said), key) in run.said
    said.add(key)
    if run is not None:
        run.said.add((id(said), key))
    return not known
