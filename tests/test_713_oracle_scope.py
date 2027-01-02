#!/usr/bin/env python3
"""#713 item 3: no answer of the oracle crosses from one board to the next, and
a leg that did not run says so.

A module-global that remembers what one board cost makes the answer depend on
RUN HISTORY, which is the class of defect #713 is about, and pcbnew is a
long-lived process, so in the GUI one slow board would poison every board
opened after it. What is remembered of a board is keyed on its bytes.

A fill that ran out of time is the other half: nobody asks for it a second time
in the same call, and the leg says that it had no fill.
"""
import ast
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_router', 'py_placer', 'py_tools'):
    sys.path.insert(0, os.path.join(ROOT, _p))

import kicad_oracle as ko  # noqa: E402

passed = failed = 0


def check(name, ok, detail=''):
    global passed, failed
    passed += bool(ok)
    failed += not ok
    print(f"  {'OK  ' if ok else 'FAIL'} {name}{(' -- ' + detail) if detail else ''}")


print("--- no module-global carries a verdict between boards")
check("_ORACLE_TIMED_OUT is gone", not hasattr(ko, '_ORACLE_TIMED_OUT'))
_src = open(os.path.join(ROOT, 'py_router', 'kicad_oracle.py'),
            encoding='utf-8').read()
_tree = ast.parse(_src)
# Module-level assignments to a mutable container are how run history leaks in.
_globals = {}
_CONTAINERISH = (ast.Call, ast.Dict, ast.List, ast.Set, ast.DictComp,
                 ast.ListComp, ast.SetComp, ast.Name)
for node in _tree.body:
    # AnnAssign as well as Assign: `_ORACLE_TIMED_OUT_2: set = set()` is the
    # exact style kicad_exact_fill._REFILL_FAILED uses. Comprehensions and a
    # bare alias (`_D = _B`) too.
    if isinstance(node, ast.Assign) and isinstance(node.value, _CONTAINERISH):
        for t in node.targets:
            if isinstance(t, ast.Name):
                _globals[t.id] = ast.dump(node.value)[:40]
    elif (isinstance(node, ast.AnnAssign) and node.value is not None
            and isinstance(node.value, _CONTAINERISH)
            and isinstance(node.target, ast.Name)):
        _globals[node.target.id] = ast.dump(node.value)[:40]
# Declared, with the reason each is allowed to persist across boards.
_ALLOWED = {
    'KICAD_CLI_CANDIDATES': 'a PATH probe, not a verdict about any board',
    '_IGNORE_SEVERITIES': 'a constant list of DRC severities',
    '_WARNED_NO_CLI': 'a once-per-process shout; changes no output',
    '_CLI_VERSION_CACHE': 'the version string a kicad-cli BINARY prints, keyed '
                          'on its path (#1432) -- a fact about the install, '
                          'never about a board',
    '_CHECKS_AS_FILLED': 'the kicad-cli BINARIES that refuse --refill-zones '
                         '(KiCad 9) -- a fact about the install as well',
}
_unregistered = sorted(set(_globals) - set(_ALLOWED))
check("every module-global container is registered with a reason",
      not _unregistered,
      f"unregistered: {_unregistered} -- a new one may carry run history")

print("\n--- behaviour: a fill that runs out of time is asked for once, and the leg says so")
import kicad_exact_fill as kef  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
_asked = []


def _out_of_time(board_file, *a, **k):
    _asked.append(board_file)
    return None, kef.RefillStatus('timeout', 'limit 300s', 300.0)


_real = kef.refill_islands_ex
kef.refill_islands_ex = _out_of_time
try:
    for n in (1, 2):
        with contextlib.redirect_stdout(io.StringIO()) as said:
            _r = ko.oracle_reconnect(BOARD, ['GND'], GridRouteConfig(), 0.2, 0.2)
        check(f"call {n}: one fill asked for, and no second round", len(_asked) == n, str(len(_asked)))
        check("   it has no fill, and says so", _r['reason'] == 'no_fill' and _r['remaining_links'] is None and 'no link source available' in said.getvalue(),
              str(_r['reason']))
finally:
    kef.refill_islands_ex = _real

print("\n--- a verdict that did not happen says why")
_avail_returns = [n for n in ast.walk(_tree)
                  if isinstance(n, ast.Return) and isinstance(n.value, ast.Dict)
                  and any(isinstance(k, ast.Constant) and k.value == 'available'
                          for k in n.value.keys)]
check("every oracle_reconnect return carries a reason",
      _avail_returns and all(
          any(isinstance(k, ast.Constant) and k.value == 'reason'
              for k in r.value.keys) for r in _avail_returns),
      f"{len(_avail_returns)} available-returns")
check("...and a human `why`",
      all(any(isinstance(k, ast.Constant) and k.value == 'why'
              for k in r.value.keys) for r in _avail_returns))

print("\n--- the consumers stopped guessing the cause")
_rp = open(os.path.join(ROOT, 'py_router', 'repair_planes.py'),
           encoding='utf-8').read()
check("repair_planes no longer blames 'kicad-cli not found' for every cause",
      "'NOTE: kicad-cli not found -- the oracle reconnect pass '" not in _rp)
check("it prints the oracle's own reason instead", "_orc.get('why'" in _rp)

_gu = open(os.path.join(ROOT, 'kicad_routing_plugin', 'gui_utils.py'),
           encoding='utf-8').read()
check("the GUI front now inspects `available` at all",
      "orc.get('available')" in _gu,
      "an oracle that could not run was indistinguishable from a clean one")
check("and says the clean result is unbacked", 'UNBACKED' in _gu)

_rt = open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8').read()
check("the plane-finalize leg reaches JSON_SUMMARY at all",
      "summary['oracle_reconnect']" in _rt,
      "it had no summary key, so available:False was invisible to consumers")

print(f"\n{passed}/{passed + failed} checks passed")
sys.exit(1 if failed else 0)
