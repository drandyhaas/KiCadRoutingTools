"""bus_events.py -- the bus step's PROGRESS EVENTS: what route_bus.py is doing, as it does it, for a reader that follows
the step while it runs (the GUI's Bus tab, a person with `tail -f`).

One JSON object a line, appended to the file the BUS_EVENTS setting names. The step sets it (run: <OUT stem>.bus/
events.jsonl, started empty) unless the caller already did, and every stage's process inherits it with the rest of the
step's settings, so the capture processes, the group's ends and each bus's own process all write to the one file.
With no BUS_EVENTS nothing is written: a stage run by itself, a bench, a harness.

    {"v": 1, "t": <epoch s>, "pid": <process>, "stage": "solve", "kind": "end", "group": "U1", "bus": "U1:U2",
     "phase": "capture", ...payload}

  stage, kind  what happened: a stage's "start" and "end", or another kind of its own. The step's stages and their payloads: docs/bus-routing.md, "Progress
               events"
  group        the source part: each source's buses are one group, those with it that go on from chip to chip
               (route_bus.bus_groups)
  bus          "SRC:DEST" as --bus names it (DEST may be U4+U3), or null for the group's own events
  phase        "capture" in a bus's capture (route_bus under ENDS_CAPTURE), whose process is stopped as soon as
               its capture stands; absent otherwise

A search says how far it has come (kind "progress": the best plan's cost and the bound proved for it, the gap between
them closing as the plan is proved): a CP-SAT solve from the solver's own progress lines (solver_progress), the search a
few lanes at a time that follows it (lane_lns), after every round of its own (plan_progress).
The search of the group's ends says what it is doing, and how many lanes and balls still wait for a place (search_progress).

A process routing one bus says so once (for_bus: the BUS_EVENTS_BUS setting, beside its other settings), and its
events -- and its stages' -- carry that bus unless they name another. An appended line is ONE os.write on a descriptor
opened O_APPEND, so the lines of the step's several processes interleave whole. A write that fails is dropped: an
event never fails a run, and nothing here is read back by the routing.
"""
import contextlib
import json
import math
import os
import re
import sys
import time

import awx_settings
import step_processes
# (last on the path: nothing that was found before is found elsewhere now)
sys.path.append(os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router')))
import progress_stages  # noqa: E402
from progress_stages import ticking  # noqa: E402, F401  (for LOOP in ticking(ITEMS): counted beside what `doing` said)

V = 1
ENV = 'BUS_EVENTS'              # the events file
BUS = 'BUS_EVENTS_BUS'          # the bus this process routes, SRC:DEST
NAME = 'events.jsonl'
_FROM_SETTINGS = object()       # (emit's group / bus not given: the process's own, from BUS)


def work_dir(out):
    """the work directory of a step writing `out`: <OUT stem>.bus/"""
    out = os.path.abspath(out)
    if out.endswith('.kicad_pcb'):
        out = out[:-len('.kicad_pcb')]
    return out + '.bus'


def default_path(out):
    """the events file of a step writing `out`: <OUT stem>.bus/events.jsonl"""
    return os.path.join(work_dir(out), NAME)


@contextlib.contextmanager
def run(work):
    """The step's events file for the block: the one the caller named (BUS_EVENTS given: appended to), else
    WORK/events.jsonl, started empty and given as BUS_EVENTS to everything inside -- the step's own events and every
    stage process it starts. Yields the path. And everything it starts knows whose run it is (step_processes.STEP: this
    process's, or the one that this is a stage of itself)"""
    own = {step_processes.STEP: awx_settings.get(step_processes.STEP) or str(os.getpid())}
    given = awx_settings.get(ENV)
    if given:
        with awx_settings.given({**awx_settings.environ(), **own}):
            yield given
        return
    path = os.path.join(os.path.abspath(work), NAME)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    try:
        if os.path.exists(path):
            os.remove(path)
    except OSError:
        pass
    with awx_settings.given({**awx_settings.environ(), **own, ENV: path}):
        yield path


def for_bus(src, dest):
    """the setting that says a process routes the bus SRC:DEST: its events, and its stages', carry it"""
    return {BUS: f'{src}:{dest}'}


_GROUP = [None]            # (for_group: the group this process works for)


def for_group(src):
    """This process works for the group of buses off SRC (the group's ends): its events that name no bus and no
    group carry it"""
    _GROUP[0] = src


def emit(stage, kind, group=_FROM_SETTINGS, bus=_FROM_SETTINGS, **payload):
    """one event, appended to BUS_EVENTS (nothing when it is unset). `bus` not given: the process's own (BUS); given
    (None included), as given. `group` not given: the bus's (progress_stages.group_of), else the process's own bus's, else the group the
    process works for (for_group)"""
    step_processes.with_parent()
    path = awx_settings.get(ENV)
    if not path:
        return
    own = awx_settings.get(BUS) or None
    if bus is _FROM_SETTINGS:
        bus = own
    if group is _FROM_SETTINGS:
        group = progress_stages.group_of(bus or own, awx_settings.get) if (bus or own) else _GROUP[0]
    rec = {'v': V, 't': round(time.time(), 3), 'pid': os.getpid(), 'stage': stage, 'kind': kind,
           'group': group, 'bus': bus}
    if bus and awx_settings.get('ENDS_CAPTURE'):
        rec['phase'] = 'capture'
    rec.update(payload)
    progress_stages.append_event(path, rec)


def read(path, offset=0):
    """(events, offset): the whole lines of `path` from byte `offset` on, each parsed (a line that is not a JSON object
    skipped), and the offset after the last whole line -- a line still being written is left for the next read"""
    try:
        with open(path, 'rb') as f:
            f.seek(offset)
            data = f.read()
    except OSError:
        return [], offset
    end = data.rfind(b'\n')
    if end < 0:
        return [], offset
    out = []
    for ln in data[:end].split(b'\n'):
        try:
            ev = json.loads(ln.decode('utf-8', errors='replace'))
        except ValueError:
            continue
        if isinstance(ev, dict):
            out.append(ev)
    return out, offset + end + 1


def doing(said):
    """What this process is at, in words, until it says something else: a "progress" event, which the row of the stage at
    work shows -- and after it, with their counts, what its loops and the functions it calls say of how far they are
    (progress_stages: ticking, doing). The tools the step runs as children say theirs themselves (line_callback)"""
    step_processes.with_parent()
    if awx_settings.get(ENV):
        run_ = progress_stages.follow(_said)
        if run_.said != said:
            run_(0, 0, said)


def _said(current, total, label=''):
    emit('work', 'progress', said=label)


def hush():
    """a copy of a process (os.fork) says nothing of what it helps the process itself with, or has words of its own"""
    progress_stages.follow(None)


_PROGRESS = re.compile(r'^#(?:Bound|\d+)\s.*?best:(\S+)\s+next:\[([^,\]]+)')


def plan_progress(stage, label, scale=1.0, every=5.0, bus=_FROM_SETTINGS):
    """What a search that betters a plan says of how far it has come: a callable (the best plan's cost, the bound proved;
    None where there is none) -> a "progress" event of STAGE: LABEL, both over SCALE (a via's worth), and the seconds
    since the callable was made. A first plan, and a better one, at once (better ones a fifth of a second apart at most),
    else at most one every EVERY seconds. BUS as emit takes it. Nothing here touches the search"""
    st = {'t0': time.time(), 'last': -math.inf, 'best': None}

    def feed(best, bound):
        if not awx_settings.get(ENV):
            return
        now = time.time()
        first = best is not None and st['best'] is None
        better = best is not None and st['best'] is not None and best < st['best']
        if not first and now - st['last'] < (0.2 if better else every):
            return
        st['last'], st['best'] = now, best
        emit(stage, 'progress', bus=bus, label=label, best=None if best is None else round(best / scale, 1),
             bound=None if bound is None else round(bound / scale, 1), secs=round(now - st['t0']))
    return feed


def solver_progress(stage, label, scale=1.0, every=5.0, then=None, bus=_FROM_SETTINGS):
    """A CP-SAT log callback's reader (the solver's parameters log_search_progress on, log_to_stdout off): each of the
    search's progress lines -- '#Bound' and '#n', 'best:B next:[L,U]' -- told to plan_progress. THEN, a callable, is given
    every line after (the solve's own reader). It reads the lines the solver writes. Returns the callback."""
    tell = plan_progress(stage, label, scale, every, bus)

    def feed(line):
        if then is not None:
            then(line)
        m = _PROGRESS.match(line)
        if not m:
            return
        try:
            best, lo = float(m.group(1)), float(m.group(2))
        except ValueError:
            return
        tell(best if math.isfinite(best) else None, lo if math.isfinite(lo) else None)
    return feed


def search_progress(stage, label, every=2.0, bus=None):
    """What a search that lays its parties one by one says of how far it is (one_search.Search.tell): a callable (what it
    is doing, how many parties still wait for a place, of how many) -> a "progress" event of STAGE, LABEL its name: a new
    thing it does at once, else at most one every EVERY seconds. With no `doing` it is still at what it said last, `left`
    of them to go by now (not given: as many). Nothing here touches the search"""
    st = {'t0': time.time(), 'last': -math.inf, 'said': None}

    def feed(doing=None, left=None, of=None):
        now, was = time.time(), st['said']
        if doing is None:
            if was is None:
                return
            doing, left, of = was[0], was[1] if left is None else left, was[2]
        st['said'] = doing, left, of
        if was is None or doing != was[0] or now - st['last'] >= every:
            st['last'] = now
            emit(stage, 'progress', bus=bus, label=label, doing=doing, left=int(left), of=int(of), secs=round(now - st['t0']))
    return feed


def watch_solve(solver, stage, label, scale=1.0, bus=_FROM_SETTINGS):
    """SOLVER (a cp_model.CpSolver with no log callback of its own) reports its search's progress as STAGE's
    "progress" events (solver_progress); nothing without BUS_EVENTS. A solver with a reader of its own is given
    solver_progress(..., then=its reader) instead"""
    if awx_settings.get(ENV):
        solver.parameters.log_search_progress = True
        solver.parameters.log_to_stdout = False
        solver.log_callback = solver_progress(stage, label, scale, bus=bus)
    return solver
