#!/usr/bin/env python3
"""The one via-pair rule both fronts call: ``fab_tiers.resolve_via_pair``.

The CLIs reach it through ``enforce_fab_floors``, the GUI through
``_effective_via_size`` (its real-dialog half is
``tests/gui_parity/test_via_pair_parity_gui.py``). Checked here, wx-free:

  1. A pair whose drill the physical floor pins holds the board's declared
     annular ring (#2113), whether it was asked for or read off the board's
     Default net class -- the GUI used to skip the rule unless both via
     override boxes were checked -- and ``enforce_fab_floors`` draws the
     same via through it.
  2. An EXPLICIT pair (both --via-size and --via-drill, or both GUI
     override boxes) caps the board ring it holds at the ring it asked
     for: max(fab ring, min(board ring, asked ring)). A class or
     self-sized pair holds the board ring as declared.
  3. A pair the floor does not pin is drawn as asked, and a pin of an
     unrelated parameter leaves it alone.
  4. A floor that declares no via and pins nothing leaves the pair alone: a
     drill wider than its pad is not grown to drill + 0.
  5. A via the rule grows is SAID on both fronts in the same words: the CLI
     guard prints ``via_ring_pin_warning``'s line, a pair that does not grow
     has none, and the GUI's ``_effective_via_size`` passes the same line to
     the run's log (``note_for_the_log``) -- it used to draw the grown via
     silently.

    python3 tests/test_resolve_via_pair.py
"""

import contextlib
import io
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import fab_tiers as ft  # noqa: E402

FAILS = []


def check(label, cond, detail=''):
    print(f"{'PASS' if cond else 'FAIL'} {label}"
          + ('' if cond else f': {detail}'))
    if not cond:
        FAILS.append(label)


def enforce(**kw):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        pinned = ft.enforce_fab_floors(4, **kw)
    return pinned, out.getvalue()


def quiet(fn, *a, **kw):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **kw)


def test_the_shared_rule():
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=0.075)
    check('a pinned drill holds the declared ring',
          (pair.size, pair.drill) == (0.30, 0.15) and pair.board_ring == 0.075,
          pair)
    pair = ft.resolve_via_pair(0.25, 0.15, 4, board_ring=0.075)
    check('a pair the floor does not pin is drawn as asked',
          (pair.size, pair.drill, pair.pinned) == (0.25, 0.15, {}), pair)
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=None)
    check('with no board ring only the fab ring is held',
          (pair.size, pair.drill) == (0.25, 0.15), pair)


def test_through_enforce_fab_floors():
    ft.set_escalation_policy('fab', {'annular': 0.10})
    pinned, log = enforce(via_size=0.25, via_drill=0.10)
    check('the CLI guard draws the shared rule\'s via',
          pinned == {'via_drill': 0.15, 'via_size': 0.35}, pinned)
    check('...and names the board ring', 'min_via_annular_width' in log, log)
    pinned, _ = enforce(via_size=0.35, via_drill=0.10)
    check('a pinned pair that already holds the board ring only moves its '
          'drill', pinned == {'via_drill': 0.15}, pinned)
    pinned, _ = enforce(track_width=0.05, via_size=0.25, via_drill=0.15)
    check('an unrelated pin leaves the via pair alone',
          set(pinned) == {'track_width'}, pinned)
    pinned, _ = enforce(via_size=0.25, via_drill=0.10, board_ring=0.075,
                        announce=False)
    check('an explicit board ring outranks the installed one',
          pinned == {'via_drill': 0.15, 'via_size': 0.30}, pinned)


def test_an_explicit_pair_holds_its_own_ring():
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=0.10, explicit=True)
    check('explicit 0.25/0.10 under a 0.10 board ring holds its own 0.075',
          (pair.size, pair.drill) == (0.30, 0.15), pair)
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=0.075, explicit=True)
    check('...and under a 0.075 board ring the same',
          (pair.size, pair.drill) == (0.30, 0.15), pair)
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=0.10, explicit=False)
    check('a class pair 0.25/0.10 under a 0.10 board ring holds it',
          (pair.size, pair.drill) == (0.35, 0.15), pair)
    pair = ft.resolve_via_pair(0.20, 0.10, 4, board_ring=0.10, explicit=True)
    check('an explicit pair asking less than the fab ring holds the fab ring',
          (pair.size, pair.drill) == (0.25, 0.15), pair)
    ft.set_escalation_policy('fab', {'annular': 0.10})
    pinned, log = enforce(via_size=0.25, via_drill=0.10, via_explicit=True)
    check('enforce_fab_floors: an explicit pair holds its own ring',
          pinned == {'via_drill': 0.15, 'via_size': 0.30}, pinned)
    check('...and says why', 'pair itself asked for' in log, log)
    pinned, _ = enforce(via_size=0.25, via_drill=0.10, via_explicit=False)
    check('enforce_fab_floors: a class pair holds the board ring',
          pinned == {'via_drill': 0.15, 'via_size': 0.35}, pinned)


def test_no_fab_via_and_no_pin_leaves_the_pair():
    real = ft.min_via_annular_ring
    ft.min_via_annular_ring = lambda *a, **k: None
    try:
        ft.set_escalation_policy('fab', {})
        pinned, _ = enforce(via_size=0.30, via_drill=0.35)
        check('no fab via ring and no pin: a drill wider than its pad is '
              'left alone', pinned == {}, pinned)
        ft.set_escalation_policy('fab', {'annular': 0.075})
        pinned, _ = enforce(via_size=0.30, via_drill=0.35)
        check('... and the board ring is not held without a pin',
              pinned == {}, pinned)
    finally:
        ft.min_via_annular_ring = real


def test_a_grown_via_is_said_on_both_fronts():
    import ast
    ft.set_escalation_policy('fab', {'annular': 0.10})
    _, log = enforce(via_size=0.25, via_drill=0.10)
    pair = ft.resolve_via_pair(0.25, 0.10, 4, board_ring=0.10)
    line = ft.via_ring_pin_warning(0.25, pair.drill, pair, 0.10)
    check('the CLI guard prints the shared line', bool(line) and line in log, (line, log))
    pair = ft.resolve_via_pair(0.25, 0.15, 4, board_ring=0.10)
    check('a pair that does not grow has no line',
          ft.via_ring_pin_warning(0.25, pair.drill, pair, 0.10) is None, pair)
    # routing_dialog.py is this branch's swig_gui.py (renamed by the IPC port).
    src = open(os.path.join(REPO, 'kicad_routing_plugin', 'routing_dialog.py'), encoding='utf-8').read()
    fn = next(n for n in ast.walk(ast.parse(src))
              if isinstance(n, ast.FunctionDef) and n.name == '_effective_via_size')
    calls = {c.func.id if isinstance(c.func, ast.Name) else getattr(c.func, 'attr', '')
             for c in ast.walk(fn) if isinstance(c, ast.Call)}
    check("the GUI's _effective_via_size says it in the run's log",
          {'via_ring_pin_warning', 'note_for_the_log'} <= calls, sorted(calls))


def main():
    tier, overrides = ft.get_default_fab_tier()
    policy, floors = ft.get_escalation_policy()
    try:
        for test in (test_the_shared_rule, test_through_enforce_fab_floors,
                     test_an_explicit_pair_holds_its_own_ring,
                     test_no_fab_via_and_no_pin_leaves_the_pair,
                     test_a_grown_via_is_said_on_both_fronts):
            ft.set_default_fab_tier(tier, overrides)
            try:
                test()
            except Exception as exc:                            # noqa: BLE001
                check(f'{test.__name__} ran', False,
                      f'{type(exc).__name__}: {exc}')
    finally:
        ft.set_default_fab_tier(tier, overrides)
        ft.set_escalation_policy(policy, floors)
    if FAILS:
        print(f'\nFAIL ({len(FAILS)})')
        return 1
    print('\nAll checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
