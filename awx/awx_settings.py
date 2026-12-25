"""awx_settings -- what awx's modules read by name: a policy (BUS_ESCALATION), a knob (BUS_SEED), a
stage's hand-off (HINT, GEO_FLIPS_FROM, SNAP_KEEP, TIES_FIRST, OWN_VIA), a cache's switch (TAUT_MEMO).

They used to read os.environ, which the drivers set for each stage's process. A routing call inside KiCad's own
process cannot write os.environ: there it is every module's. So a module asks here --
`awx_settings.get('TAUT_MEMO', '0')`, its own default kept -- and a caller running the whole route in its own
process GIVES the values for the call (`with awx_settings.given(values):`), the whole of them, as an environment is
the whole of a child process's. With nothing given the environment answers, as it always has: the harness's
scripts, and a stage run as a process of its own, read exactly what they read before.

A value a module reads when it is imported is fixed by the first import in a process; whole_route's in-process runner
gives every stage the same policy, so what an early stage's import read is what a later stage would have.
"""
import contextlib
import os

#: THE CHAIN'S ROUTE STEP GIVES THE SUPPLY PADS THEIR VIAS IN THE PLAN IT MAKES OF ITS NETS: the two settings of the
#: shared router that say so. chain_after_bus.CHAIN_ENV holds them, read from here, and the bus step's ask of that
#: plan for the pads reads them here too (route_bus.plan_boxed_start) -- what the route step will ask of a board, the
#: bus step asks, by one definition
CHAIN_PLAN_PADS = {'KICAD_PLAN_TAPS': '1', 'KICAD_PLAN_TAPS_CUT': '3'}

#: THE CHAIN'S PLAN: what every step autoroute runs has. The route step plans a run's nets together, with the vias of the
#: supply pads its routes would strand (KICAD_PLAN_TOGETHER, CHAIN_PLAN_PADS); the rescue gives a net in k parts 2(k-1)
#: gap tries (KICAD_RESCUE_TRIES_BY_PARTS). One already set in the environment is kept as it is
CHAIN_PLAN = {'KICAD_PLAN_TOGETHER': '1', **CHAIN_PLAN_PADS, 'KICAD_RESCUE_TRIES_BY_PARTS': '1'}

#: THE BUS CHAIN'S SETTINGS: what the steps after a kept bus step run with beside it -- the route passes after a rung's
#: first may rip any copper the earlier passes laid, from a budget of 3,000,000 iterations (KICAD_AUTOROUTE_LATER_RIP /
#: _ITERATIONS). autoroute sets them for the steps after its bus step when it keeps it (Chain.env); chain_after_bus,
#: which runs that chain on a board a bus step already routed, sets them for its run
CHAIN_ENV = {
    **CHAIN_PLAN,
    'KICAD_AUTOROUTE_LATER_RIP': '1',
    'KICAD_AUTOROUTE_LATER_ITERATIONS': '3000000',
}

_GIVEN = []                 # a stack of the values given: the innermost answers
# the names read while a stage runs in this process and its run is recorded (stage_memo): each set gets every name
# asked for, and '*' for a copy of them all
_WATCH = []


def _source():
    return _GIVEN[-1] if _GIVEN else os.environ


def get(name, default=None):
    """the value NAME has, else DEFAULT (os.environ.get)"""
    for w_ in _WATCH:
        w_.add(name)
    return _source().get(name, default)


def req(name):
    """the value NAME has, a KeyError when it has none (os.environ[name])"""
    for w_ in _WATCH:
        w_.add(name)
    return _source()[name]


def environ():
    """a copy of every value: a child process's environment, or a key made of every variable"""
    for w_ in _WATCH:
        w_.add('*')
    return dict(_source())


@contextlib.contextmanager
def given(values):
    """VALUES answer for every awx module inside the block, the environment unread and unwritten"""
    _GIVEN.append(dict(values))
    try:
        yield
    finally:
        _GIVEN.pop()
